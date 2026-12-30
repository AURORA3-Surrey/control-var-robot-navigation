# soft stop through the gatekeeper, then zero velocity and motor power off

import argparse
import json
import threading
import time
import urllib.request
try:
    import rclpy
    from geometry_msgs.msg import TwistStamped
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from std_srvs.srv import SetBool
    HAS_ROS = True
except ImportError:
    HAS_ROS = False

OPENER = urllib.request.build_opener(urllib.request.ProxyHandler({}))


def ask(url, data=None):
    with OPENER.open(url, data, timeout=1.0) as response:
        return json.load(response)


def stop_gatekeeper(url, answered):
    # soft stop, returns when the robot is not moving
    try:
        moving = ask(url + '/stop', b'{}')['moving']
        answered.set()
        if not moving:
            print('no move running, the next one is refused')
            return
        end = time.monotonic() + 3.0
        while ask(url + '/status')['state'] == 'moving':
            if time.monotonic() > end:
                print('still moving after 3 s, USE MANUAL STOP ON ROBOT')
                return
            time.sleep(0.05)
        print('robot stopped')
    except Exception as error:
        print(f'not confirmed by {url} ({error!r}), USE MANUAL STOP ON ROBOT')
    finally:
        answered.set()


def send_zeros(args):
    # zero cmd_vel burst, then motor power off
    if not HAS_ROS:
        raise SystemExit('no zeros sent')
    try:
        from rclpy.signals import SignalHandlerOptions
        rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    except (ImportError, TypeError):
        rclpy.init()
    node = rclpy.create_node('stop')
    log = node.get_logger()
    pub = node.create_publisher(TwistStamped, args.cmd_vel_topic, QoSProfile(
        reliability=ReliabilityPolicy.RELIABLE, history=HistoryPolicy.KEEP_LAST, depth=10))
    client = node.create_client(SetBool, args.motor_power_service)
    sent = 0
    try:
        try:
            for _ in range(args.bursts):
                msg = TwistStamped()  # all zero
                msg.header.stamp = node.get_clock().now().to_msg()
                pub.publish(msg)
                sent += 1
                rclpy.spin_once(node, timeout_sec=0.02)
                time.sleep(0.02)
        except KeyboardInterrupt:
            log.warning(f'interrupted after {sent}/{args.bursts} zeros')
        log.info(f'{sent}/{args.bursts} zero commands published on {args.cmd_vel_topic}')

        if args.keep_motors_on:
            log.info('motor power left on (--keep-motors-on)')
        elif client.wait_for_service(timeout_sec=2.0):
            future = client.call_async(SetBool.Request(data=False))
            rclpy.spin_until_future_complete(node, future, timeout_sec=3.0)
            if future.done() and future.result() is not None and future.result().success:
                log.info('motor power OFF')
            else:
                log.warning('motor power off failed')
        else:
            log.warning(f'{args.motor_power_service} service not found')
    except KeyboardInterrupt:
        log.warning('interrupted, motor power state unconfirmed')
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--gatekeeper', default='http://cpr-do150-0092.surrey.ac.uk:8000')
    p.add_argument('--cmd-vel-topic', default='/do150_0092/cmd_vel')
    p.add_argument('--motor-power-service', default='/motor_power')
    p.add_argument('--bursts', type=int, default=20)
    p.add_argument('--keep-motors-on', action='store_true')
    args = p.parse_args()

    answered = threading.Event()
    asking = threading.Thread(target=stop_gatekeeper, args=(args.gatekeeper, answered),
                              daemon=True)
    try:
        asking.start()
        if answered.wait(1.0):
            asking.join(5.0)
        else:
            print('no answer from the gatekeeper, USE MANUAL STOP ON ROBOT')
    except KeyboardInterrupt:
        print('gatekeeper not awaited')
    try:
        send_zeros(args)
    finally:
        asking.join(10.0)


if __name__ == '__main__':
    main()
