"""Shared pieces for the Chapter 30 DDS labs: a loopback-only Cyclone DDS configuration,
and ROS 2 message types written as DDS types.

ROS 2 does not invent its own network: every topic is a DDS topic. A ROS 2 topic
/chatter of type std_msgs/msg/String is the DDS topic "rt/chatter" with the DDS type
"std_msgs::msg::dds_::String_", and the bytes on the wire are standard CDR. So the
dataclasses below, with the same field order and types as the .msg files of ROS 2 Jazzy
(saved in sources/ros2-jazzy.txt), produce the same samples a ROS 2 node would.

Everything is kept on this computer: Cyclone DDS uses only the loopback interface, no
multicast, and finds the other programs through unicast to 127.0.0.1 (what ROS 2 Jazzy
does with ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST). The domain is 42, not the default 0,
so nothing else on the machine can be disturbed.
"""
import time
from dataclasses import dataclass, field

import cyclonedds.idl.types as t
from cyclonedds.idl import IdlStruct

DOMAIN = 42


def cyclone_xml(loss_permille=0, max_message=None):
    """Cyclone DDS configuration as an XML string (CYCLONEDDS_URI accepts one directly).

    loss_permille   drop this many of every 1,000 outgoing UDP packets
                    (Cyclone's test setting Internal/Test/XmitLossiness)
    max_message     largest UDP payload in bytes (General/MaxMessageSize; default
                    14,720 B; 1,400 B mimics a network whose packets must fit one
                    1,500-byte Ethernet or Wi-Fi frame)
    """
    general = '<Interfaces><NetworkInterface name="lo"/></Interfaces>' \
              '<AllowMulticast>false</AllowMulticast>'
    if max_message:
        general += f"<MaxMessageSize>{int(max_message)}B</MaxMessageSize>"
    test = f"<Internal><Test><XmitLossiness>{int(loss_permille)}</XmitLossiness>" \
           "</Test></Internal>" if loss_permille else ""
    return ('<CycloneDDS><Domain Id="any">'
            f"<General>{general}</General>"
            "<Discovery><ParticipantIndex>auto</ParticipantIndex>"
            "<MaxAutoParticipantIndex>30</MaxAutoParticipantIndex>"
            '<Peers><Peer Address="127.0.0.1"/></Peers></Discovery>'
            f"{test}</Domain></CycloneDDS>")


# --- ROS 2 Jazzy messages as DDS types (field order and types as in the .msg files) ---

@dataclass
class Time_(IdlStruct, typename="builtin_interfaces::msg::dds_::Time_"):
    sec: t.int32 = 0
    nanosec: t.uint32 = 0


@dataclass
class Header_(IdlStruct, typename="std_msgs::msg::dds_::Header_"):
    stamp: Time_ = field(default_factory=Time_)
    frame_id: str = ""


@dataclass
class Point_(IdlStruct, typename="geometry_msgs::msg::dds_::Point_"):
    x: t.float64 = 0.0
    y: t.float64 = 0.0
    z: t.float64 = 0.0


@dataclass
class Quaternion_(IdlStruct, typename="geometry_msgs::msg::dds_::Quaternion_"):
    x: t.float64 = 0.0
    y: t.float64 = 0.0
    z: t.float64 = 0.0
    w: t.float64 = 1.0


@dataclass
class Pose_(IdlStruct, typename="geometry_msgs::msg::dds_::Pose_"):
    position: Point_ = field(default_factory=Point_)
    orientation: Quaternion_ = field(default_factory=Quaternion_)


@dataclass
class PoseStamped_(IdlStruct, typename="geometry_msgs::msg::dds_::PoseStamped_"):
    header: Header_ = field(default_factory=Header_)
    pose: Pose_ = field(default_factory=Pose_)


@dataclass
class Image_(IdlStruct, typename="sensor_msgs::msg::dds_::Image_"):
    header: Header_ = field(default_factory=Header_)
    height: t.uint32 = 0
    width: t.uint32 = 0
    encoding: str = ""
    is_bigendian: t.uint8 = 0
    step: t.uint32 = 0
    data: t.sequence[t.uint8] = field(default_factory=list)     # uint8[] in the .msg


@dataclass
class String_(IdlStruct, typename="std_msgs::msg::dds_::String_"):
    data: str = ""


def stamp_now():
    """A ROS-style time stamp (seconds and nanoseconds) from the system clock."""
    ns = time.time_ns()
    return Time_(sec=ns // 1_000_000_000, nanosec=ns % 1_000_000_000)


def stamp_ns(s):
    return s.sec * 1_000_000_000 + s.nanosec
