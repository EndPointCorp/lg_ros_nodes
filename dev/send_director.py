#!/usr/bin/env python3
"""Publish a director scene to /director/scene. Runs INSIDE the lg-ros container.

Written in ROS dialect like the rest of the repo -- dev/send-director.sh
transpiles it to the vpros dialect before copying it in, so you never edit two
copies. Do not run it on the headnode; there is no ROS master there.

  send_director.py <scene.json>
  send_director.py --url URL [--viewport V] [--delay S] [--duration S] ...

The synthesized-scene form is a convenience for exercising per-asset timing:
it builds a one-window `image` scene carrying delay_seconds / duration_seconds
in activity_config.
"""
import argparse
import json
import sys

import rospy
from interactivespaces_msgs.msg import GenericMessage


def build_scene(args):
    activity_config = {}
    if args.delay:
        activity_config['delay_seconds'] = args.delay
    if args.duration:
        activity_config['duration_seconds'] = args.duration
    if args.transparent:
        activity_config['transparent'] = True
    return {
        'description': 'synthesized by dev/send-director.sh',
        # 666 is the attract loop's "do not advance" sentinel
        'duration': args.scene_duration,
        'name': args.name,
        'resource_uri': '',
        'slug': args.name.replace(' ', '-').lower(),
        'windows': [{
            'activity': args.activity,
            'activity_config': activity_config,
            'assets': [args.url],
            'presentation_viewport': args.viewport,
            'x_coord': args.x,
            'y_coord': args.y,
            'width': args.width,
            'height': args.height,
        }],
    }


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('scene', nargs='?', help='path to a director scene .json')
    p.add_argument('--url', help='asset url (synthesize a one-window scene)')
    p.add_argument('--activity', default='image')
    p.add_argument('--viewport', default='center')
    p.add_argument('--delay', type=float, default=0.0, help='delay_seconds')
    p.add_argument('--duration', type=float, default=0.0, help='duration_seconds')
    p.add_argument('--transparent', action='store_true')
    p.add_argument('--x', type=int, default=350)
    p.add_argument('--y', type=int, default=437)
    p.add_argument('--width', type=int, default=742)
    p.add_argument('--height', type=int, default=609)
    p.add_argument('--name', default='dev test scene')
    p.add_argument('--scene-duration', type=float, default=666,
                   help='scene-level duration; 666 tells the attract loop not to advance')
    p.add_argument('--topic', default='/director/scene')
    p.add_argument('--settle', type=float, default=2.0,
                   help='seconds to stay alive after publishing so the latched message lands')
    args = p.parse_args()

    if args.scene:
        with open(args.scene) as f:
            scene = json.load(f)
    elif args.url:
        scene = build_scene(args)
    else:
        p.error('need either a scene .json or --url')

    message = json.dumps(scene)
    msg = GenericMessage()
    msg.type = 'json'
    msg.message = message

    rospy.init_node('dev_send_director', anonymous=True)
    pub = rospy.Publisher(args.topic, GenericMessage, queue_size=10, latch=True)
    rospy.sleep(1)  # let the connection establish before publishing
    pub.publish(msg)
    windows = scene.get('windows', [])
    print('published %d-window scene (%d bytes) to %s'
          % (len(windows), len(message), args.topic))
    for w in windows:
        cfg = w.get('activity_config', {})
        print('  %-8s %-12s delay=%s duration=%s %s'
              % (w.get('activity'), w.get('presentation_viewport'),
                 cfg.get('delay_seconds', 0), cfg.get('duration_seconds', 0),
                 (w.get('assets') or [''])[0]))
    rospy.sleep(args.settle)
    return 0


if __name__ == '__main__':
    sys.exit(main())
