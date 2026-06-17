#!/usr/bin/env python3
import http.server
import os
import socketserver

import rospkg
import rospy


PORT = 8080


def main():
    rospack = rospkg.RosPack()
    web_dir = os.path.join(rospack.get_path('inventory_inspection'), 'web')
    os.chdir(web_dir)
    rospy.init_node('web_server')
    httpd = socketserver.TCPServer(('', PORT), http.server.SimpleHTTPRequestHandler)
    rospy.loginfo(f'Serving {web_dir} at http://localhost:{PORT}')
    httpd.serve_forever()


if __name__ == '__main__':
    main()
