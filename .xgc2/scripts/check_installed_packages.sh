#!/usr/bin/env bash
set -euo pipefail

reject_match() {
  if grep "$@"; then
    echo "Unexpected content matched a package exclusion check" >&2
    return 1
  else
    test "$?" -eq 1
  fi
}

for definition in mavros-px4-sitl px4-sitl-fs150; do
  test -f "/usr/share/xgc2/process-definitions/${definition}.json"
done
test -x /opt/ros/noetic/lib/gazebo_sim_fs150_sitl/start_mavros.py
test -x /opt/ros/noetic/lib/gazebo_sim_fs150_sitl/start_sitl.py

ROS_DISTRO="${ROS_DISTRO:-noetic}"
# Noetic environment hooks read unset optional ROS variables.
set +u
source "/opt/ros/${ROS_DISTRO}/setup.bash"
set -u

dpkg -s ros-noetic-xgc-gazebo-sim-fs150-sitl >/dev/null
test "$(rospack find gazebo_sim_fs150_sitl)" = "/opt/ros/${ROS_DISTRO}/share/gazebo_sim_fs150_sitl"
test -x "/opt/ros/${ROS_DISTRO}/lib/gazebo_sim_fs150_sitl/generate_fs150_sitl_params.py"
test -x "/opt/ros/${ROS_DISTRO}/lib/gazebo_sim_fs150_sitl/render_fs150_indoor_sdf.py"
test -f "/opt/ros/${ROS_DISTRO}/share/gazebo_sim_fs150_sitl/config/generated/fs150-sitl.params"
test -f "/opt/ros/${ROS_DISTRO}/share/gazebo_sim_fs150_sitl/launch/fs150.launch"
test -s "/opt/ros/${ROS_DISTRO}/share/gazebo_sim_fs150_sitl/models/fs150/iris.sdf"
cat >/tmp/fs150-test-base.sdf <<'EOF'
<sdf version="1.6">
  <model name="iris">
    <link name="base_link">
      <inertial>
        <mass>0.260</mass>
        <inertia>
          <ixx>0.001</ixx>
          <ixy>0</ixy>
          <ixz>0</ixz>
          <iyy>0.001</iyy>
          <iyz>0</iyz>
          <izz>0.002</izz>
        </inertia>
      </inertial>
    </link>
    <include><uri>model://gps</uri><name>gps0</name></include>
    <joint name="gps0_joint" type="fixed">
      <child>gps0::link</child>
      <parent>base_link</parent>
    </joint>
    <plugin name="magnetometer_plugin" filename="libgazebo_magnetometer_plugin.so"/>
    <plugin name="barometer_plugin" filename="libgazebo_barometer_plugin.so"/>
    <plugin name="mavlink_interface" filename="libgazebo_mavlink_interface.so">
      <magSubTopic>/mag</magSubTopic>
      <baroSubTopic>/baro</baroSubTopic>
    </plugin>
  </model>
</sdf>
EOF
"/opt/ros/${ROS_DISTRO}/lib/gazebo_sim_fs150_sitl/render_fs150_indoor_sdf.py" \
  --base-sdf /tmp/fs150-test-base.sdf \
  --output /tmp/fs150-test-indoor.sdf >/tmp/fs150-test-render.log
reject_match -q '^removed ' /tmp/fs150-test-render.log
grep -q 'updated 1 x gps include gps0' /tmp/fs150-test-render.log
grep -q 'updated 1 x gps joint gps0_joint' /tmp/fs150-test-render.log
reject_match -q 'gps0' /tmp/fs150-test-indoor.sdf
grep -q '<mass>0.275</mass>' /tmp/fs150-test-indoor.sdf
grep -q 'magnetometer_plugin' /tmp/fs150-test-indoor.sdf
grep -q 'barometer_plugin' /tmp/fs150-test-indoor.sdf
grep -q 'magSubTopic' /tmp/fs150-test-indoor.sdf
grep -q 'baroSubTopic' /tmp/fs150-test-indoor.sdf

"/opt/ros/${ROS_DISTRO}/lib/gazebo_sim_fs150_sitl/render_fs150_indoor_sdf.py" \
  --base-sdf /tmp/fs150-test-base.sdf \
  --output /tmp/fs150-test-stripped.sdf \
  --strip-mag true \
  --strip-baro true >/tmp/fs150-test-strip-render.log
grep -q 'updated 1 x gps include gps0' /tmp/fs150-test-strip-render.log
reject_match -q 'gps0' /tmp/fs150-test-stripped.sdf
reject_match -q 'magnetometer_plugin' /tmp/fs150-test-stripped.sdf
reject_match -q 'barometer_plugin' /tmp/fs150-test-stripped.sdf
reject_match -q 'magSubTopic' /tmp/fs150-test-stripped.sdf
reject_match -q 'baroSubTopic' /tmp/fs150-test-stripped.sdf

sim_share="/opt/ros/${ROS_DISTRO}/share/gazebo_sim_fs150_sitl"
vis="/opt/ros/${ROS_DISTRO}/lib/libxgc2_fs150_rotor_visual.so"
test -s "$vis"
# gzclient maps the rendering stack at program startup, before plugin loading.
# Recreate this order so GLdispatch gets static TLS on Focal AArch64.
LD_PRELOAD=libgazebo_rendering.so.11 python3 - "$vis" <<'PYTHON'
import ctypes
import os
import sys

# Reject an ignored or missing preload. Resolve the actual plugin with no lazy bindings.
ctypes.CDLL("libgazebo_rendering.so.11", mode=os.RTLD_NOW | os.RTLD_NOLOAD)
plugin = ctypes.CDLL(sys.argv[1], mode=os.RTLD_NOW)
getattr(plugin, "RegisterPlugin")
PYTHON
test -s "/usr/share/doc/ros-${ROS_DISTRO}-xgc-gazebo-sim-fs150-sitl/copyright"
# The generated profile must not encode identity or hardware calibration.
test ! -d "$sim_share/firmware"
test ! -d "$sim_share/reports"
test ! -d "$sim_share/docs"
test ! -e "$sim_share/config/generated/fs150-sitl.selection.csv"
cp "$sim_share/config/sitl_profile.params" /tmp/fixture.params
printf '1\t1\tSYS_AUTOSTART\t4011\t6\n1\t1\tCAL_ACC0_ID\t777\t6\n' >> /tmp/fixture.params
"/opt/ros/${ROS_DISTRO}/lib/gazebo_sim_fs150_sitl/generate_fs150_sitl_params.py" \
  --source /tmp/fixture.params \
  --output /tmp/fs150-sitl.params \
  --selection-report /tmp/fs150-sitl.selection.csv \
  --no-runtime-baseline

grep -q 'MPC_THR_HOVER' /tmp/fs150-sitl.params
grep -q 'EKF2_AID_MASK' /tmp/fs150-sitl.params
grep -q $'COM_ARM_WO_GPS\t1\t6' /tmp/fs150-sitl.params
grep -q $'EKF2_GPS_CHECK\t0\t6' /tmp/fs150-sitl.params
grep -q $'NAV_DLL_ACT\t2\t6' /tmp/fs150-sitl.params
grep -q $'NAV_RCL_ACT\t2\t6' /tmp/fs150-sitl.params
grep -q $'COM_OBL_ACT\t0\t6' /tmp/fs150-sitl.params
grep -q $'COM_RC_IN_MODE\t1\t6' /tmp/fs150-sitl.params
grep -q $'COM_RCL_EXCEPT\t4\t6' /tmp/fs150-sitl.params
grep -q $'EKF2_EV_DELAY\t10\t9' /tmp/fs150-sitl.params
grep -q 'COM_RC_IN_MODE,1,6,include,sitl_override' /tmp/fs150-sitl.selection.csv
grep -q 'COM_RCL_EXCEPT,4,6,include,sitl_override' /tmp/fs150-sitl.selection.csv
grep -q 'EKF2_EV_DELAY,10,9,include,sitl_override' /tmp/fs150-sitl.selection.csv
reject_match -q $'SYS_HAS_GPS\t0\t6' /tmp/fs150-sitl.params
reject_match -q $'SYS_HAS_BARO\t0\t6' /tmp/fs150-sitl.params
reject_match -q $'SYS_HAS_MAG\t0\t6' /tmp/fs150-sitl.params
grep -q 'SYS_AUTOSTART,4011,6,exclude' /tmp/fs150-sitl.selection.csv
grep -q 'CAL_ACC0_ID,777,6,exclude' /tmp/fs150-sitl.selection.csv
cmp /tmp/fs150-sitl.params "$sim_share/config/generated/fs150-sitl.params"

echo "Installed FS150 SITL package check passed"
