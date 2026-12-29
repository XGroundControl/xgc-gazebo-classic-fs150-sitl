#!/usr/bin/env python3
import os
import subprocess
import sys
import random
import re
import signal
import threading
import time
import xmlrpc.client

import yaml


def validate_namespace(value):
    value = value[1:] if value.startswith('/') else value
    if len(value) > 128 or not re.fullmatch(r'[A-Za-z][A-Za-z0-9_]*(?:/[A-Za-z][A-Za-z0-9_]*)*', value):
        raise SystemExit('invalid ROS namespace')
    return value

# MAVROS owns its private namespace for this launch. Merge the trusted
# documents in rosparam load order, including nested dictionaries and _ns.
# A single setParam replaces the complete namespace, including stale keys.
# No other robot's namespace may be addressed by the same operation.
def parameter_tree(namespace, documents):
    merged = {}

    def put(prefix, name, value):
        if not isinstance(name, str) or not name or name.startswith("~"):
            raise SystemExit("invalid private MAVROS parameter name")
        target = name if name.startswith("/") else prefix.rstrip("/") + "/" + name
        if not target.startswith(namespace + "/"):
            raise SystemExit("MAVROS parameter outside its private namespace: " + target)
        parts = target[len(namespace)+1:].split("/")
        if not all(re.fullmatch(r"[A-Za-z0-9_]+", part) for part in parts):
            raise SystemExit("invalid private MAVROS parameter path: " + target)
        if isinstance(value, dict):
            for key, item in value.items():
                put(target, key, item)
            return
        current = merged
        for part in parts[:-1]:
            if not isinstance(current.get(part), dict):
                current[part] = {}
            current = current[part]
        current[parts[-1]] = value

    for document in documents:
        scope = document.get("_ns", "")
        if not isinstance(scope, str) or scope.startswith("~"):
            raise SystemExit("invalid MAVROS parameter namespace")
        prefix = (scope if scope.startswith("/") else namespace + "/" + scope).rstrip("/")
        if prefix != namespace and not prefix.startswith(namespace + "/"):
            raise SystemExit("MAVROS configuration outside its private namespace")
        for name, value in document.items():
            if name != "_ns":
                put(prefix, name, value)
    # Invalid nulls, keys or out-of-range XML-RPC integers must fail before
    # modifying the master or retrying a permanent input error.
    try:
        xmlrpc.client.dumps((merged,))
    except (OverflowError, TypeError, ValueError) as exc:
        raise SystemExit("invalid MAVROS parameter value: " + str(exc))
    return merged


def master_identity(master):
    response = master.getPid("/mavros_launcher")
    if response[0] != 1:
        raise RuntimeError("master identity is unavailable")
    run_id = master.getParam("/mavros_launcher", "/run_id")
    return response[2], run_id[2] if run_id[0] == 1 else ""


def replaced(previous, current):
    return previous is not None and (current[0] != previous[0] or
        bool(current[1] and previous[1] and current[1] != previous[1]))


def configure_master(master, identity, namespace, tree):
    result = master.setParam("/mavros_launcher", namespace, tree)
    if result[0] != 1:
        raise RuntimeError("master rejected private MAVROS parameters")
    current = master_identity(master)
    if replaced(identity, current):
        raise RuntimeError("master changed during MAVROS parameter bootstrap")
    return current if current[1] else identity


def ros_set_value(key, text):
    if text in ("", "''", '""'):
        return ""
    value = yaml.safe_load(text)
    if value is None:
        raise SystemExit("MAVROS parameter " + key + " must not be null")
    return value


class MasterTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 1.0
        return connection


def main(argv=None):
    executable, namespace, node_name, config_files, instance, *settings = sys.argv[1:] if argv is None else argv
    if not instance.isdecimal() or not 0 <= int(instance) <= 243:
        raise SystemExit("invalid SITL instance")
    instance = int(instance)
    namespace = validate_namespace(namespace)
    if not re.fullmatch(r"[A-Za-z][A-Za-z0-9_]*", node_name):
        raise SystemExit("invalid MAVROS node name")
    private_namespace = "/" + namespace + "/" + node_name
    parameter_documents = []
    for config_file in filter(None, config_files.split(",")):
        with open(config_file, "r", encoding="utf-8") as stream:
            for document in yaml.load_all(stream, Loader=getattr(yaml, "CSafeLoader", yaml.SafeLoader)):
                if document is None:
                    continue
                if not isinstance(document, dict):
                    raise SystemExit("MAVROS config documents must be mappings: " + config_file)
                parameter_documents.append(document)
    overrides = {
        "fcu_url": f"udp://:{15000 + instance}@127.0.0.1:{15300 + instance}",
        "target_system_id": instance + 1,
        "target_component_id": 1,
    }
    for setting in settings:
        key, separator, value = setting.partition("=")
        if not separator or not key:
            raise SystemExit("invalid trusted ROS parameter setting " + repr(setting))
        if key.startswith("/") or key.split("/")[0] in ("_ns", "fcu_url", "target_system_id", "target_component_id", "use_sim_time"):
            raise SystemExit("SITL instance owns MAVROS parameter " + key)
        overrides[key] = ros_set_value(key, value)
    clock = os.environ.get("XGC_ROS_USE_SIM_TIME", "false").lower()
    if clock not in ("true", "false"):
        raise SystemExit("XGC_ROS_USE_SIM_TIME must be a boolean")
    overrides["use_sim_time"] = clock == "true"
    parameter_documents.append(overrides)
    parameters = parameter_tree(private_namespace, parameter_documents)
    stopping = threading.Event()
    child = None
    def stop(signum, frame):
        stopping.set()
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    master = xmlrpc.client.ServerProxy(os.environ["ROS_MASTER_URI"], transport=MasterTransport())
    bound_identity = None
    ceiling, last_log, suppressed = 0.25, None, 0
    try:
        while not stopping.is_set():
            if child is not None and child.poll() is not None:
                return child.returncode
            try:
                identity = master_identity(master)
                if replaced(bound_identity, identity):
                    print("ROS master replaced; ending bound MAVROS", file=sys.stderr, flush=True)
                    return 1
                if child is None:
                    # This launcher owns only its node's parameter bootstrap.
                    # The FCU is a data peer: MAVROS binds UDP and waits itself.
                    identity = configure_master(master, identity, private_namespace, parameters)
                    if stopping.is_set():
                        break
                    arguments = [executable, "__name:=" + node_name, "__ns:=/" + namespace,
                                 "/use_sim_time:=" + private_namespace + "/use_sim_time"]
                    # A local executable error is independent of master readiness.
                    # Report it once to the process supervisor, without rewriting
                    # parameters or retrying a broken installation indefinitely.
                    try:
                        child = subprocess.Popen(arguments)
                    except (OSError, ValueError, subprocess.SubprocessError) as exc:
                        print("Cannot start MAVROS executable %r: %s" % (executable, exc),
                              file=sys.stderr, flush=True)
                        return 127 if isinstance(exc, FileNotFoundError) else 126
                    bound_identity = identity
                elif identity[1] and not bound_identity[1]:
                    # roscore can publish /run_id after its socket is bound.
                    # Learning that first value is not a master replacement.
                    bound_identity = identity
                ceiling, last_log, suppressed = 0.25, None, 0
                stopping.wait(10)
            except (OSError, ValueError, RuntimeError, xmlrpc.client.Error) as error:
                suppressed += 1
                now = time.monotonic()
                if last_log is None or now - last_log >= 10:
                    print("ROS master unavailable: %s (%d failed attempts since last summary)" %
                          (error, suppressed), file=sys.stderr, flush=True)
                    last_log, suppressed = now, 0
                stopping.wait(random.uniform(0, ceiling))
                ceiling = min(30, ceiling * 2)
    finally:
        if child is not None:
            if child.poll() is None:
                child.terminate()
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    child.kill()
            child.wait()
        master.__exit__(None, None, None)
    return 0


if __name__ == "__main__":
    sys.exit(main())
