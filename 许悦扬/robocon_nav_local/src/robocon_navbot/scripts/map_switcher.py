#!/usr/bin/env python3
"""Continuous simulation-time debounce and observed-map confirmation."""
import hashlib
import math
from pathlib import Path
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from ament_index_python.packages import get_package_share_directory
from nav_msgs.msg import Odometry, OccupancyGrid
from std_msgs.msg import String
from nav2_msgs.srv import LoadMap, ClearEntireCostmap
from layer_logic import LayerGate, Thresholds, target_layer


def signature(values):
    return hashlib.sha256(bytes(v+1 for v in values)).hexdigest()


def pgm_signature(path):
    magic,size,maximum,pixels=path.read_bytes().split(b'\n',3)
    width,height=map(int,size.split())
    if magic!=b'P5' or maximum!=b'255' or len(pixels)!=width*height:
        raise ValueError(f'Unsupported generated PGM: {path}')
    # PGM north-to-south; OccupancyGrid southwest-to-northeast.
    ros_pixels=b''.join(pixels[r*width:(r+1)*width] for r in range(height-1,-1,-1))
    values=[100 if v==0 else (0 if v==254 else -1) for v in ros_pixels]
    return width,height,signature(values)


class MapSwitcher(Node):
    def __init__(self):
        super().__init__('map_switcher')
        self.declare_parameter('maps_dir',str(Path(get_package_share_directory('robocon_navbot'))/'maps'))
        self.declare_parameter('initial_map','ground')
        self.declare_parameter('stable_seconds',0.8)
        self.declare_parameter('min_samples',5)
        self.declare_parameter('cooldown',1.0)
        self.declare_parameter('max_gap',0.3)
        self.declare_parameter('ground_to_l1',0.34)
        self.declare_parameter('up_to_l2',0.78)
        self.declare_parameter('down_from_l1',0.26)
        self.declare_parameter('down_from_l2',0.72)
        self.declare_parameter('clear_costmaps_on_switch',True)
        gp=self.get_parameter
        self.initial=gp('initial_map').value
        if self.initial not in ('ground','l1','l2','full_field'):
            raise ValueError('Invalid initial_map')
        self.maps=Path(gp('maps_dir').value)
        self.expected={name:pgm_signature(self.maps/f'{name}.pgm') for name in ('ground','l1','l2','full_field')}
        thresholds=Thresholds(ground_to_l1=float(gp('ground_to_l1').value),
                              up_to_l2=float(gp('up_to_l2').value),
                              down_from_l1=float(gp('down_from_l1').value),
                              down_from_l2=float(gp('down_from_l2').value))
        self.gate=LayerGate('ground' if self.initial=='full_field' else self.initial,
                            stable=float(gp('stable_seconds').value),
                            min_samples=int(gp('min_samples').value),
                            max_gap=float(gp('max_gap').value),
                            cooldown=float(gp('cooldown').value),
                            thresholds=thresholds)
        self.observed=None
        self.pending=None
        self.needs_sync=False
        self.retry_after=0.0
        self.last_received=None
        self.clear_pending={}
        self.clear_deadline=0.0
        self.published_layer=None
        self.client=self.create_client(LoadMap,'/map_server/load_map')
        self.clear_clients=[self.create_client(ClearEntireCostmap,s) for s in
                            ('/global_costmap/clear_entirely_global_costmap',
                             '/local_costmap/clear_entirely_local_costmap')]
        self.create_subscription(Odometry,'/ground_truth_pose',self.on_pose,qos_profile_sensor_data)
        qos=QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL,reliability=ReliabilityPolicy.RELIABLE)
        self.layer_pub=self.create_publisher(String,'/robocon/map_layer_ready',qos)
        self.create_subscription(OccupancyGrid,'/map',self.on_map,qos)
        self.create_timer(0.1,self.tick)
        self.get_logger().info(f'Initial={self.initial}; thresholds={thresholds.__dict__}; '
                               f'stable={self.gate.stable}s/{self.gate.min_samples} samples; '
                               f'clear_costmaps_on_switch={gp("clear_costmaps_on_switch").value}')

    def on_map(self,msg):
        # This package uses a shared, fixed world origin and resolution.
        if msg.header.frame_id!='map' or abs(msg.info.resolution-0.05)>1e-5:
            self.observed=None
            return
        origin=msg.info.origin
        if abs(origin.position.x+5.6)>1e-4 or abs(origin.position.y+5.6)>1e-4 or abs(origin.orientation.w-1)>1e-5:
            self.observed=None
            return
        key=(msg.info.width,msg.info.height,signature(msg.data))
        self.observed=next((name for name,value in self.expected.items() if key==value),None)

    def on_pose(self,msg):
        if msg.header.frame_id not in ('world','map'):
            self.gate.reset()
            return
        p=msg.pose.pose.position
        if not all(math.isfinite(v) for v in (p.x,p.y,p.z)) or not -0.1<=p.z<=1.2:
            self.gate.reset()
            return
        stamp=msg.header.stamp.sec+msg.header.stamp.nanosec*1e-9
        self.last_received=time.monotonic()
        self.gate.ingest(p.z,stamp)

    def clear_costmaps(self,layer):
        self.clear_deadline=time.monotonic()+3.0
        for srv in self.clear_clients:
            if srv.service_is_ready():
                self.clear_pending[srv.srv_name]=srv.call_async(ClearEntireCostmap.Request())
            else:
                self.get_logger().warn(f'{srv.srv_name} not ready after map={layer}')

    def publish_layer(self, layer):
        if layer != self.published_layer:
            self.layer_pub.publish(String(data=layer))
            self.published_layer=layer
            self.get_logger().info(f'Navigation map ready: {layer}')

    def tick(self):
        wall=time.monotonic()
        for name,future in list(self.clear_pending.items()):
            if future.done():
                try:
                    future.result()
                except Exception as exc:
                    self.get_logger().error(f'Costmap clear failed: {name}: {exc}')
                del self.clear_pending[name]
            elif wall >= self.clear_deadline:
                future.cancel()
                del self.clear_pending[name]
                self.get_logger().warn(f'等待 {name} 清图响应超时，继续使用已确认的 /map')
        if self.clear_pending:
            return
        if not self.pending and self.observed:
            self.publish_layer(self.observed)
        if self.initial=='full_field':
            return
        if self.pending:
            future,layer,started,ack=self.pending
            if not ack and future.done():
                try:
                    result=future.result()
                    if result is None or result.result!=LoadMap.Response.RESULT_SUCCESS:
                        raise RuntimeError('load_map rejected')
                    ack=True
                    self.pending=(future,layer,started,ack)
                except Exception as exc:
                    self.get_logger().error(f'{exc}; retrying')
                    self.pending=None
                    self.needs_sync=True
                    self.retry_after=wall+2
                    self.gate.reset()
                    return
            if ack and self.observed==layer:
                self.gate.commit(layer,self.gate.last_stamp or 0.0)
                self.pending=None
                self.needs_sync=False
                self.get_logger().info(f'Confirmed map={layer}')
                if self.get_parameter('clear_costmaps_on_switch').value:
                    self.clear_costmaps(layer)
                return
            if wall-started>10:
                if not future.done():
                    self.client.remove_pending_request(future)
                    future.cancel()
                self.pending=None
                self.needs_sync=True
                self.retry_after=wall+2
                self.gate.reset()
                self.get_logger().error('Timed out waiting for service and matching /map; resynchronizing')
            return
        if self.last_received is None or wall-self.last_received>0.5:
            self.gate.reset()
            return
        # A delayed old response or another caller can change the actual map.
        if self.observed in ('ground','l1','l2') and self.observed!=self.gate.current:
            self.gate.commit(self.observed,self.gate.last_stamp or 0.0)
        if wall<self.retry_after or not self.client.service_is_ready():
            return
        layer=self.gate.ready
        if layer is None:
            if not self.needs_sync:
                return
            layer=self.gate.current
        request=LoadMap.Request()
        request.map_url=str(self.maps/f'{layer}.yaml')
        self.publish_layer('switching')
        self.pending=(self.client.call_async(request),layer,wall,False)
        self.get_logger().info(f'Request map={layer}; waiting for confirmation')


def main():
    rclpy.init()
    node=MapSwitcher()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__=='__main__':
    main()
