"""多车控制台数据模型与配置结构。"""
from typing import Literal, Optional
from pydantic import BaseModel, Field

UpstreamSource = Literal["mock", "rosbridge", "udp_bridge"]
PoseSource = Literal["odom", "odom_raw", "integrate", "none"]
OdomSource = Literal["auto", "odom", "odom_raw"]
CmdLoopHz = Literal[20, 50, 100]


class ConnectionConfig(BaseModel):
    odomSource: OdomSource = "auto"
    upstreamSource: UpstreamSource = "mock"
    carHost: str = "10.120.83.211"
    rosbridgePort: int = Field(default=9090, ge=1, le=65535)
    udpPort: int = Field(default=9000, ge=1, le=65535)
    carCmdPort: int = Field(default=9001, ge=1, le=65535)


class MapPose(BaseModel):
    x: float = Field(allow_inf_nan=False, ge=-10000, le=10000)
    y: float = Field(allow_inf_nan=False, ge=-10000, le=10000)
    yawDeg: float = Field(allow_inf_nan=False, ge=-360, le=360)


class RobotConfig(BaseModel):
    odomSource: OdomSource = "auto"
    id: str = Field(min_length=1, max_length=32)
    name: str = Field(min_length=1, max_length=32)
    color: str = "#4CC2D6"
    upstreamSource: UpstreamSource = "mock"
    carHost: str = "192.168.137.55"
    rosbridgePort: int = Field(default=9090, ge=1, le=65535)
    udpPort: int = Field(default=9000, ge=1, le=65535)
    carCmdPort: int = Field(default=9001, ge=1, le=65535)
    offsetX: float = 0.0
    offsetY: float = 0.0
    offsetYawDeg: float = 0.0
    speedScale: float = Field(default=1.0, ge=0.5, le=1.5)
    enabled: bool = True

    def to_connection_config(self) -> ConnectionConfig:
        return ConnectionConfig(
            odomSource=self.odomSource,
            upstreamSource=self.upstreamSource,
            carHost=self.carHost,
            rosbridgePort=self.rosbridgePort,
            udpPort=self.udpPort,
            carCmdPort=self.carCmdPort,
        )


class RobotCreateRequest(BaseModel):
    odomSource: OdomSource = "auto"
    id: Optional[str] = None
    name: str = Field(min_length=1, max_length=32)
    color: str = "#4CC2D6"
    upstreamSource: UpstreamSource = "rosbridge"
    carHost: str = "192.168.137.55"
    rosbridgePort: int = Field(default=9090, ge=1, le=65535)
    udpPort: int = Field(default=9000, ge=1, le=65535)
    carCmdPort: int = Field(default=9001, ge=1, le=65535)
    offsetX: float = 0.0
    offsetY: float = 0.0
    offsetYawDeg: float = 0.0
    speedScale: float = Field(default=1.0, ge=0.5, le=1.5)
    enabled: bool = True


class FleetSettings(BaseModel):
    cmdLoopHz: int = Field(default=100, ge=10, le=100)


class SyncMissionRequest(BaseModel):
    robotIds: list[str] = Field(min_length=1)
    vx: float = Field(default=0.3, ge=-1.0, le=1.0)
    vy: float = Field(default=0.0, ge=-1.0, le=1.0)
    wz: float = Field(default=0.0, ge=-3.0, le=3.0)
    durationSec: float = Field(default=3.0, gt=0.1, le=30.0)
    distanceM: Optional[float] = Field(default=None, gt=0.0, le=50.0)


class Waypoint(BaseModel):
    x: float = Field(allow_inf_nan=False)
    y: float = Field(allow_inf_nan=False)


class ClientControlMessage(BaseModel):
    avoidance: bool = True
    speed: float = Field(default=0.25, ge=0.05, le=0.25, allow_inf_nan=False)
    origin: Optional[Waypoint] = None
    fault: Optional[Literal["stale", "jump", "blocked"]] = None
    points: Optional[list[Waypoint]] = Field(default=None, min_length=1, max_length=64)
    type: Literal[
        "teleop_acquire",
        "teleop_release",
        "cmd_vel",
        "group_acquire",
        "group_release",
        "group_cmd_vel",
        "halt",
        "halt_all",
        "navigate",
        "nav_pulse",
        "demo_fault",
        "ping",
    ]
    x: Optional[float] = Field(default=None, allow_inf_nan=False)
    y: Optional[float] = Field(default=None, allow_inf_nan=False)
    robotId: Optional[str] = None
    robotIds: Optional[list[str]] = None
    vx: Optional[float] = 0.0
    vy: Optional[float] = 0.0
    wz: Optional[float] = 0.0
