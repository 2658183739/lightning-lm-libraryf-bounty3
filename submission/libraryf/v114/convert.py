"""Convert SJTU legged wheel ROS1 bag. Preserve bag and sensor stamps, top sensor 141."""
import sys
from pathlib import Path
import rosbag2_py as bag
from rosbags.rosbag1 import Reader
from rosbags.typesys import get_typestore, get_types_from_msg, Stores

def convert(src,dst):
    r1=get_typestore(Stores.ROS2_HUMBLE)
    w=bag.SequentialWriter()
    topics={'/livox/imu_10_192_1_141':'/livox/imu','/livox/lidar_10_192_1_141':'/livox/lidar'}
    with Reader(Path(src)) as r:
        cs=[c for c in r.connections if c.topic in topics]
        assert len(cs)==2
        w.open(bag.StorageOptions(uri=dst,storage_id='sqlite3'),bag.ConverterOptions('cdr','cdr'))
        for c in cs:
            if c.msgtype.endswith('CustomMsg'):
                r1.register({k:v for k,v in get_types_from_msg(c.msgdef.data,c.msgtype).items() if k.startswith("livox_")})
            print(c.topic,c.msgtype,c.msgcount,flush=True)
            w.create_topic(bag.TopicMetadata(name=topics[c.topic],type=c.msgtype,serialization_format='cdr'))
        n=0
        for c,t,d in r.messages(connections=cs):
            body=r1.ros1_to_cdr(d,c.msgtype)
            w.write(topics[c.topic],bytes(body),t)
            n+=1
        assert n==sum(c.msgcount for c in cs)
    del w

if __name__=='__main__':convert(*sys.argv[1:])
