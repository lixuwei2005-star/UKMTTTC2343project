#!/usr/bin/env python3
"""Ground-truth localization replacement for AMCL.

Reads the TIAGo's world pose from /gazebo/model_states (this is exact
ground truth, since the warehouse map's origin equals the Gazebo world
origin). Combines it with the odom->base_footprint TF to broadcast the
map->odom correction at ~30 Hz, exactly like AMCL would. Also republishes
/amcl_pose so consumers (Web UI, etc.) keep working unchanged.

Params (private namespace):
    ~model_name           (str)   default 'tiago'      — gazebo model name
    ~base_frame           (str)   default 'base_footprint'
    ~odom_frame           (str)   default 'odom'
    ~map_frame            (str)   default 'map'
    ~publish_rate_hz      (float) default 30.0
    ~transform_tolerance  (float) default 0.5         — seconds the
        broadcast map->odom TF stamp is post-dated into the future, matching
        AMCL's behavior. Required so DWA's `lookup_transform(map, odom, t)`
        at plan-pose stamps (which can be a few ms ahead of our latest
        broadcast) doesn't fail with an extrapolation error and abort the
        controller. Only affects the map->odom TF stamp; /amcl_pose is
        stamped at real current time.
"""
import numpy as np
import rospy
import tf2_ros
import tf.transformations as tft
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import (PoseWithCovarianceStamped, TransformStamped,
                               Pose)


def pose_to_matrix(pose: Pose) -> np.ndarray:
    t = tft.translation_matrix(
        [pose.position.x, pose.position.y, pose.position.z])
    r = tft.quaternion_matrix(
        [pose.orientation.x, pose.orientation.y,
         pose.orientation.z, pose.orientation.w])
    return tft.concatenate_matrices(t, r)


def transform_to_matrix(t) -> np.ndarray:
    tr = tft.translation_matrix(
        [t.translation.x, t.translation.y, t.translation.z])
    ro = tft.quaternion_matrix(
        [t.rotation.x, t.rotation.y, t.rotation.z, t.rotation.w])
    return tft.concatenate_matrices(tr, ro)


def matrix_to_transform(M, stamp, parent, child) -> TransformStamped:
    tr = tft.translation_from_matrix(M)
    q = tft.quaternion_from_matrix(M)
    msg = TransformStamped()
    msg.header.stamp = stamp
    msg.header.frame_id = parent
    msg.child_frame_id = child
    msg.transform.translation.x = tr[0]
    msg.transform.translation.y = tr[1]
    msg.transform.translation.z = tr[2]
    msg.transform.rotation.x = q[0]
    msg.transform.rotation.y = q[1]
    msg.transform.rotation.z = q[2]
    msg.transform.rotation.w = q[3]
    return msg


class GTLocalizer:
    def __init__(self):
        self.model_name = rospy.get_param('~model_name', 'tiago')
        self.base_frame = rospy.get_param('~base_frame', 'base_footprint')
        self.odom_frame = rospy.get_param('~odom_frame', 'odom')
        self.map_frame = rospy.get_param('~map_frame', 'map')
        self.rate_hz = float(rospy.get_param('~publish_rate_hz', 30.0))
        self.transform_tolerance = float(
            rospy.get_param('~transform_tolerance', 0.5))

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()

        # No latch -- this is a live pose stream and subscribers (Web UI,
        # RViz) expect continuous updates, not a single cached message.
        self.amcl_pub = rospy.Publisher(
            '/amcl_pose', PoseWithCovarianceStamped, queue_size=1)

        self.latest_truth = None  # geometry_msgs/Pose, in world frame
        self.latest_truth_stamp = None
        self.missing_warned = False

        rospy.Subscriber('/gazebo/model_states', ModelStates,
                         self._models_cb, queue_size=1)

        rospy.loginfo("[gt_localization] tracking gazebo model '%s' "
                      "publishing %s->%s at %.1f Hz "
                      "(transform_tolerance=%.3fs)",
                      self.model_name, self.map_frame,
                      self.odom_frame, self.rate_hz,
                      self.transform_tolerance)

    def _models_cb(self, msg: ModelStates):
        try:
            idx = msg.name.index(self.model_name)
        except ValueError:
            if not self.missing_warned:
                rospy.logwarn_throttle(
                    5.0,
                    "[gt_localization] model '%s' not in /gazebo/model_states "
                    "(have: %s)", self.model_name, list(msg.name))
                self.missing_warned = True
            return
        self.latest_truth = msg.pose[idx]
        self.latest_truth_stamp = rospy.Time.now()

    def _publish_amcl_pose(self, pose: Pose, stamp):
        m = PoseWithCovarianceStamped()
        m.header.stamp = stamp
        m.header.frame_id = self.map_frame
        m.pose.pose = pose
        # Tiny covariance — this is ground truth.
        m.pose.covariance = [0.0] * 36
        for i in (0, 7, 14, 21, 28, 35):
            m.pose.covariance[i] = 1e-6
        self.amcl_pub.publish(m)

    def spin(self):
        rate = rospy.Rate(self.rate_hz)
        odom_warned = False
        while not rospy.is_shutdown():
            truth = self.latest_truth   # snapshot — callback may overwrite
            if truth is None:
                rospy.loginfo_throttle(
                    5.0, "[gt_localization] waiting for /gazebo/model_states ...")
                rate.sleep()
                continue

            stamp = rospy.Time.now()

            # Always publish /amcl_pose with the current ground truth, even
            # if the odom->base_footprint TF lookup below fails. The Web UI
            # uses /amcl_pose for its live position read-out; gating it on
            # the TF was making the UI freeze whenever the slow sim missed
            # a TF window.
            self._publish_amcl_pose(truth, stamp)

            try:
                # Latest available transform; small stamp mismatch is fine
                # since both ground truth and TF are sim-time-stamped.
                tf_odom_base = self.tf_buffer.lookup_transform(
                    self.odom_frame, self.base_frame,
                    rospy.Time(0), rospy.Duration(0.1))
            except (tf2_ros.LookupException,
                    tf2_ros.ConnectivityException,
                    tf2_ros.ExtrapolationException) as e:
                if not odom_warned:
                    rospy.logwarn("[gt_localization] waiting for %s->%s TF: %s",
                                  self.odom_frame, self.base_frame, e)
                    odom_warned = True
                rate.sleep()
                continue
            odom_warned = False

            T_map_base = pose_to_matrix(truth)
            T_odom_base = transform_to_matrix(tf_odom_base.transform)
            T_map_odom = T_map_base.dot(tft.inverse_matrix(T_odom_base))

            # Post-date the TF stamp into the future by transform_tolerance
            # (same trick AMCL uses). DWA's controller frequently looks up
            # map->odom at scan/plan stamps that are a few ms ahead of our
            # latest broadcast; without post-dating, tf2 refuses to
            # extrapolate and DWA aborts with "Could not get local plan".
            tf_stamp = stamp + rospy.Duration(self.transform_tolerance)
            tf_msg = matrix_to_transform(
                T_map_odom, tf_stamp, self.map_frame, self.odom_frame)
            self.tf_broadcaster.sendTransform(tf_msg)

            rate.sleep()


def main():
    rospy.init_node('gt_localization')
    # Sanity: require sim time so ground truth and TF align under Gazebo time.
    if not rospy.get_param('/use_sim_time', False):
        rospy.logwarn("[gt_localization] /use_sim_time is not true — "
                      "this node assumes Gazebo simulated time.")
    GTLocalizer().spin()


if __name__ == '__main__':
    main()
