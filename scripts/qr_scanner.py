#!/usr/bin/env python3
import rospy, cv2
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
from pyzbar import pyzbar

class QRScanner:
    def __init__(self):
        rospy.init_node('qr_scanner')
        self.bridge = CvBridge()
        self.image_topic = rospy.get_param('~image_topic', '/xtion/rgb/image_raw')
        self.scan_rate = rospy.get_param('~scan_rate', 2.0)
        self.pub = rospy.Publisher('/inspection/qr_detected', String, queue_size=10)
        self.last_image = None
        rospy.Subscriber(self.image_topic, Image, self.image_cb, queue_size=1)
        rospy.loginfo(f'qr_scanner: {self.image_topic} @ {self.scan_rate} Hz')

    def image_cb(self, msg):
        self.last_image = msg

    def run(self):
        r = rospy.Rate(self.scan_rate)
        while not rospy.is_shutdown():
            if self.last_image is not None:
                try:
                    img = self.bridge.imgmsg_to_cv2(self.last_image, 'bgr8')
                    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
                    for res in pyzbar.decode(gray):
                        data = res.data.decode('utf-8')
                        rospy.loginfo(f'QR detected: {data}')
                        self.pub.publish(data)
                except Exception as e:
                    rospy.logwarn(f'qr_scanner error: {e}')
            r.sleep()

if __name__ == '__main__':
    QRScanner().run()
