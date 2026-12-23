import lidar_pb2 as _lidar_pb2
from google.protobuf.internal import containers as _containers
from google.protobuf.internal import enum_type_wrapper as _enum_type_wrapper
from google.protobuf import descriptor as _descriptor
from google.protobuf import message as _message
from collections.abc import Iterable as _Iterable, Mapping as _Mapping
from typing import ClassVar as _ClassVar, Optional as _Optional, Union as _Union

DESCRIPTOR: _descriptor.FileDescriptor

class SensorLink(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    SENSOR_LINK_UNKNOWN: _ClassVar[SensorLink]
    SENSOR_LINK_NOT_APPLICABLE: _ClassVar[SensorLink]
    SENSOR_LINK_DISCONNECTED: _ClassVar[SensorLink]
    SENSOR_LINK_CONNECTED_IDLE: _ClassVar[SensorLink]
    SENSOR_LINK_STREAMING: _ClassVar[SensorLink]

class SlamStrategy(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    SLAM_STRATEGY_ODOMETRY: _ClassVar[SlamStrategy]
    SLAM_STRATEGY_POSE_GRAPH: _ClassVar[SlamStrategy]

class SlamMode(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    SLAM_MODE_MAPPING: _ClassVar[SlamMode]
    SLAM_MODE_LOCALIZATION: _ClassVar[SlamMode]

class LocalizationState(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    LOCALIZATION_STATE_UNKNOWN: _ClassVar[LocalizationState]
    LOCALIZATION_STATE_INITIALIZING: _ClassVar[LocalizationState]
    LOCALIZATION_STATE_TRACKING: _ClassVar[LocalizationState]
    LOCALIZATION_STATE_LOST: _ClassVar[LocalizationState]
    LOCALIZATION_STATE_WAITING_FOR_POSE: _ClassVar[LocalizationState]

class AlignmentReason(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    ALIGNMENT_REASON_NONE: _ClassVar[AlignmentReason]
    ALIGNMENT_REASON_ACCEPTED: _ClassVar[AlignmentReason]
    ALIGNMENT_REASON_TOO_FEW_POINTS: _ClassVar[AlignmentReason]
    ALIGNMENT_REASON_NO_GRAVITY: _ClassVar[AlignmentReason]
    ALIGNMENT_REASON_SEARCH_TOO_LARGE: _ClassVar[AlignmentReason]
    ALIGNMENT_REASON_NO_CONVERGENCE: _ClassVar[AlignmentReason]
    ALIGNMENT_REASON_TOO_FEW_MATCHES: _ClassVar[AlignmentReason]
    ALIGNMENT_REASON_LOW_MATCHED_FRACTION: _ClassVar[AlignmentReason]
    ALIGNMENT_REASON_HIGH_RMS: _ClassVar[AlignmentReason]
    ALIGNMENT_REASON_AMBIGUOUS: _ClassVar[AlignmentReason]
    ALIGNMENT_REASON_DEGENERATE: _ClassVar[AlignmentReason]

class RequestKind(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    REQUEST_KIND_NONE: _ClassVar[RequestKind]
    REQUEST_KIND_SET_POSE: _ClassVar[RequestKind]
    REQUEST_KIND_SET_MODE: _ClassVar[RequestKind]

class RequestResult(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    REQUEST_RESULT_NONE: _ClassVar[RequestResult]
    REQUEST_RESULT_APPLIED: _ClassVar[RequestResult]
    REQUEST_RESULT_NO_OP: _ClassVar[RequestResult]
    REQUEST_RESULT_REFUSED: _ClassVar[RequestResult]
    REQUEST_RESULT_SUPERSEDED: _ClassVar[RequestResult]

class CameraFeed(int, metaclass=_enum_type_wrapper.EnumTypeWrapper):
    __slots__ = ()
    CAMERA_FEED_UNKNOWN: _ClassVar[CameraFeed]
    CAMERA_FEED_OFF: _ClassVar[CameraFeed]
    CAMERA_FEED_NO_FRAMES: _ClassVar[CameraFeed]
    CAMERA_FEED_RECEIVING: _ClassVar[CameraFeed]
SENSOR_LINK_UNKNOWN: SensorLink
SENSOR_LINK_NOT_APPLICABLE: SensorLink
SENSOR_LINK_DISCONNECTED: SensorLink
SENSOR_LINK_CONNECTED_IDLE: SensorLink
SENSOR_LINK_STREAMING: SensorLink
SLAM_STRATEGY_ODOMETRY: SlamStrategy
SLAM_STRATEGY_POSE_GRAPH: SlamStrategy
SLAM_MODE_MAPPING: SlamMode
SLAM_MODE_LOCALIZATION: SlamMode
LOCALIZATION_STATE_UNKNOWN: LocalizationState
LOCALIZATION_STATE_INITIALIZING: LocalizationState
LOCALIZATION_STATE_TRACKING: LocalizationState
LOCALIZATION_STATE_LOST: LocalizationState
LOCALIZATION_STATE_WAITING_FOR_POSE: LocalizationState
ALIGNMENT_REASON_NONE: AlignmentReason
ALIGNMENT_REASON_ACCEPTED: AlignmentReason
ALIGNMENT_REASON_TOO_FEW_POINTS: AlignmentReason
ALIGNMENT_REASON_NO_GRAVITY: AlignmentReason
ALIGNMENT_REASON_SEARCH_TOO_LARGE: AlignmentReason
ALIGNMENT_REASON_NO_CONVERGENCE: AlignmentReason
ALIGNMENT_REASON_TOO_FEW_MATCHES: AlignmentReason
ALIGNMENT_REASON_LOW_MATCHED_FRACTION: AlignmentReason
ALIGNMENT_REASON_HIGH_RMS: AlignmentReason
ALIGNMENT_REASON_AMBIGUOUS: AlignmentReason
ALIGNMENT_REASON_DEGENERATE: AlignmentReason
REQUEST_KIND_NONE: RequestKind
REQUEST_KIND_SET_POSE: RequestKind
REQUEST_KIND_SET_MODE: RequestKind
REQUEST_RESULT_NONE: RequestResult
REQUEST_RESULT_APPLIED: RequestResult
REQUEST_RESULT_NO_OP: RequestResult
REQUEST_RESULT_REFUSED: RequestResult
REQUEST_RESULT_SUPERSEDED: RequestResult
CAMERA_FEED_UNKNOWN: CameraFeed
CAMERA_FEED_OFF: CameraFeed
CAMERA_FEED_NO_FRAMES: CameraFeed
CAMERA_FEED_RECEIVING: CameraFeed

class Empty(_message.Message):
    __slots__ = ()
    def __init__(self) -> None: ...

class Pose3D(_message.Message):
    __slots__ = ("x", "y", "z", "phi", "omega", "theta", "localization_state", "mode")
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    Z_FIELD_NUMBER: _ClassVar[int]
    PHI_FIELD_NUMBER: _ClassVar[int]
    OMEGA_FIELD_NUMBER: _ClassVar[int]
    THETA_FIELD_NUMBER: _ClassVar[int]
    LOCALIZATION_STATE_FIELD_NUMBER: _ClassVar[int]
    MODE_FIELD_NUMBER: _ClassVar[int]
    x: float
    y: float
    z: float
    phi: float
    omega: float
    theta: float
    localization_state: LocalizationState
    mode: SlamMode
    def __init__(self, x: _Optional[float] = ..., y: _Optional[float] = ..., z: _Optional[float] = ..., phi: _Optional[float] = ..., omega: _Optional[float] = ..., theta: _Optional[float] = ..., localization_state: _Optional[_Union[LocalizationState, str]] = ..., mode: _Optional[_Union[SlamMode, str]] = ...) -> None: ...

class MapStreamRequest(_message.Message):
    __slots__ = ("epoch", "start_offset", "max_points_per_chunk")
    EPOCH_FIELD_NUMBER: _ClassVar[int]
    START_OFFSET_FIELD_NUMBER: _ClassVar[int]
    MAX_POINTS_PER_CHUNK_FIELD_NUMBER: _ClassVar[int]
    epoch: int
    start_offset: int
    max_points_per_chunk: int
    def __init__(self, epoch: _Optional[int] = ..., start_offset: _Optional[int] = ..., max_points_per_chunk: _Optional[int] = ...) -> None: ...

class MapStreamChunk(_message.Message):
    __slots__ = ("epoch", "first_offset", "next_offset", "points")
    EPOCH_FIELD_NUMBER: _ClassVar[int]
    FIRST_OFFSET_FIELD_NUMBER: _ClassVar[int]
    NEXT_OFFSET_FIELD_NUMBER: _ClassVar[int]
    POINTS_FIELD_NUMBER: _ClassVar[int]
    epoch: int
    first_offset: int
    next_offset: int
    points: _lidar_pb2.PointCloud3
    def __init__(self, epoch: _Optional[int] = ..., first_offset: _Optional[int] = ..., next_offset: _Optional[int] = ..., points: _Optional[_Union[_lidar_pb2.PointCloud3, _Mapping]] = ...) -> None: ...

class PoseQuat(_message.Message):
    __slots__ = ("x", "y", "z", "qw", "qx", "qy", "qz")
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    Z_FIELD_NUMBER: _ClassVar[int]
    QW_FIELD_NUMBER: _ClassVar[int]
    QX_FIELD_NUMBER: _ClassVar[int]
    QY_FIELD_NUMBER: _ClassVar[int]
    QZ_FIELD_NUMBER: _ClassVar[int]
    x: float
    y: float
    z: float
    qw: float
    qx: float
    qy: float
    qz: float
    def __init__(self, x: _Optional[float] = ..., y: _Optional[float] = ..., z: _Optional[float] = ..., qw: _Optional[float] = ..., qx: _Optional[float] = ..., qy: _Optional[float] = ..., qz: _Optional[float] = ...) -> None: ...

class KeyframeStreamRequest(_message.Message):
    __slots__ = ("epoch", "next_keyframe_id")
    EPOCH_FIELD_NUMBER: _ClassVar[int]
    NEXT_KEYFRAME_ID_FIELD_NUMBER: _ClassVar[int]
    epoch: int
    next_keyframe_id: int
    def __init__(self, epoch: _Optional[int] = ..., next_keyframe_id: _Optional[int] = ...) -> None: ...

class KeyframeEpoch(_message.Message):
    __slots__ = ("epoch",)
    EPOCH_FIELD_NUMBER: _ClassVar[int]
    epoch: int
    def __init__(self, epoch: _Optional[int] = ...) -> None: ...

class KeyframeAdded(_message.Message):
    __slots__ = ("epoch", "id", "pose", "cloud")
    EPOCH_FIELD_NUMBER: _ClassVar[int]
    ID_FIELD_NUMBER: _ClassVar[int]
    POSE_FIELD_NUMBER: _ClassVar[int]
    CLOUD_FIELD_NUMBER: _ClassVar[int]
    epoch: int
    id: int
    pose: PoseQuat
    cloud: _lidar_pb2.PointCloud3
    def __init__(self, epoch: _Optional[int] = ..., id: _Optional[int] = ..., pose: _Optional[_Union[PoseQuat, _Mapping]] = ..., cloud: _Optional[_Union[_lidar_pb2.PointCloud3, _Mapping]] = ...) -> None: ...

class KeyframePoses(_message.Message):
    __slots__ = ("epoch", "graph_version", "poses")
    EPOCH_FIELD_NUMBER: _ClassVar[int]
    GRAPH_VERSION_FIELD_NUMBER: _ClassVar[int]
    POSES_FIELD_NUMBER: _ClassVar[int]
    epoch: int
    graph_version: int
    poses: _containers.RepeatedCompositeFieldContainer[KeyframePoseEntry]
    def __init__(self, epoch: _Optional[int] = ..., graph_version: _Optional[int] = ..., poses: _Optional[_Iterable[_Union[KeyframePoseEntry, _Mapping]]] = ...) -> None: ...

class KeyframePoseEntry(_message.Message):
    __slots__ = ("id", "pose")
    ID_FIELD_NUMBER: _ClassVar[int]
    POSE_FIELD_NUMBER: _ClassVar[int]
    id: int
    pose: PoseQuat
    def __init__(self, id: _Optional[int] = ..., pose: _Optional[_Union[PoseQuat, _Mapping]] = ...) -> None: ...

class KeyframeStreamMessage(_message.Message):
    __slots__ = ("epoch_reset", "added", "poses")
    EPOCH_RESET_FIELD_NUMBER: _ClassVar[int]
    ADDED_FIELD_NUMBER: _ClassVar[int]
    POSES_FIELD_NUMBER: _ClassVar[int]
    epoch_reset: KeyframeEpoch
    added: KeyframeAdded
    poses: KeyframePoses
    def __init__(self, epoch_reset: _Optional[_Union[KeyframeEpoch, _Mapping]] = ..., added: _Optional[_Union[KeyframeAdded, _Mapping]] = ..., poses: _Optional[_Union[KeyframePoses, _Mapping]] = ...) -> None: ...

class RequestOutcome(_message.Message):
    __slots__ = ("request_id", "kind", "result", "reason")
    REQUEST_ID_FIELD_NUMBER: _ClassVar[int]
    KIND_FIELD_NUMBER: _ClassVar[int]
    RESULT_FIELD_NUMBER: _ClassVar[int]
    REASON_FIELD_NUMBER: _ClassVar[int]
    request_id: int
    kind: RequestKind
    result: RequestResult
    reason: str
    def __init__(self, request_id: _Optional[int] = ..., kind: _Optional[_Union[RequestKind, str]] = ..., result: _Optional[_Union[RequestResult, str]] = ..., reason: _Optional[str] = ...) -> None: ...

class LocalizationStatus(_message.Message):
    __slots__ = ("state", "episode_request_id", "last_request", "recent_requests", "alignment_reason", "alignment_matched_fraction", "alignment_rms_m", "alignment_uniqueness", "alignment_translation_information", "alignment_rotation_information", "has_tracking_fit", "tracking_matched_fraction", "tracking_rms_m", "map_points", "map_voxels", "attempts", "lost_scans", "lost_runs", "longest_lost_run")
    STATE_FIELD_NUMBER: _ClassVar[int]
    EPISODE_REQUEST_ID_FIELD_NUMBER: _ClassVar[int]
    LAST_REQUEST_FIELD_NUMBER: _ClassVar[int]
    RECENT_REQUESTS_FIELD_NUMBER: _ClassVar[int]
    ALIGNMENT_REASON_FIELD_NUMBER: _ClassVar[int]
    ALIGNMENT_MATCHED_FRACTION_FIELD_NUMBER: _ClassVar[int]
    ALIGNMENT_RMS_M_FIELD_NUMBER: _ClassVar[int]
    ALIGNMENT_UNIQUENESS_FIELD_NUMBER: _ClassVar[int]
    ALIGNMENT_TRANSLATION_INFORMATION_FIELD_NUMBER: _ClassVar[int]
    ALIGNMENT_ROTATION_INFORMATION_FIELD_NUMBER: _ClassVar[int]
    HAS_TRACKING_FIT_FIELD_NUMBER: _ClassVar[int]
    TRACKING_MATCHED_FRACTION_FIELD_NUMBER: _ClassVar[int]
    TRACKING_RMS_M_FIELD_NUMBER: _ClassVar[int]
    MAP_POINTS_FIELD_NUMBER: _ClassVar[int]
    MAP_VOXELS_FIELD_NUMBER: _ClassVar[int]
    ATTEMPTS_FIELD_NUMBER: _ClassVar[int]
    LOST_SCANS_FIELD_NUMBER: _ClassVar[int]
    LOST_RUNS_FIELD_NUMBER: _ClassVar[int]
    LONGEST_LOST_RUN_FIELD_NUMBER: _ClassVar[int]
    state: LocalizationState
    episode_request_id: int
    last_request: RequestOutcome
    recent_requests: _containers.RepeatedCompositeFieldContainer[RequestOutcome]
    alignment_reason: AlignmentReason
    alignment_matched_fraction: float
    alignment_rms_m: float
    alignment_uniqueness: float
    alignment_translation_information: float
    alignment_rotation_information: float
    has_tracking_fit: bool
    tracking_matched_fraction: float
    tracking_rms_m: float
    map_points: int
    map_voxels: int
    attempts: int
    lost_scans: int
    lost_runs: int
    longest_lost_run: int
    def __init__(self, state: _Optional[_Union[LocalizationState, str]] = ..., episode_request_id: _Optional[int] = ..., last_request: _Optional[_Union[RequestOutcome, _Mapping]] = ..., recent_requests: _Optional[_Iterable[_Union[RequestOutcome, _Mapping]]] = ..., alignment_reason: _Optional[_Union[AlignmentReason, str]] = ..., alignment_matched_fraction: _Optional[float] = ..., alignment_rms_m: _Optional[float] = ..., alignment_uniqueness: _Optional[float] = ..., alignment_translation_information: _Optional[float] = ..., alignment_rotation_information: _Optional[float] = ..., has_tracking_fit: bool = ..., tracking_matched_fraction: _Optional[float] = ..., tracking_rms_m: _Optional[float] = ..., map_points: _Optional[int] = ..., map_voxels: _Optional[int] = ..., attempts: _Optional[int] = ..., lost_scans: _Optional[int] = ..., lost_runs: _Optional[int] = ..., longest_lost_run: _Optional[int] = ...) -> None: ...

class CameraStatus(_message.Message):
    __slots__ = ("feed", "frame_age_ms", "frames_received", "frames_lost", "rate_hz", "width", "height")
    FEED_FIELD_NUMBER: _ClassVar[int]
    FRAME_AGE_MS_FIELD_NUMBER: _ClassVar[int]
    FRAMES_RECEIVED_FIELD_NUMBER: _ClassVar[int]
    FRAMES_LOST_FIELD_NUMBER: _ClassVar[int]
    RATE_HZ_FIELD_NUMBER: _ClassVar[int]
    WIDTH_FIELD_NUMBER: _ClassVar[int]
    HEIGHT_FIELD_NUMBER: _ClassVar[int]
    feed: CameraFeed
    frame_age_ms: int
    frames_received: int
    frames_lost: int
    rate_hz: float
    width: int
    height: int
    def __init__(self, feed: _Optional[_Union[CameraFeed, str]] = ..., frame_age_ms: _Optional[int] = ..., frames_received: _Optional[int] = ..., frames_lost: _Optional[int] = ..., rate_hz: _Optional[float] = ..., width: _Optional[int] = ..., height: _Optional[int] = ...) -> None: ...

class SlamStatus(_message.Message):
    __slots__ = ("sensor_link", "sensor_address", "scan_age_ms", "imu_age_ms", "strategy", "graph_version", "keyframes", "loop_closures", "mode", "localization", "confidence", "confidence_window", "camera")
    SENSOR_LINK_FIELD_NUMBER: _ClassVar[int]
    SENSOR_ADDRESS_FIELD_NUMBER: _ClassVar[int]
    SCAN_AGE_MS_FIELD_NUMBER: _ClassVar[int]
    IMU_AGE_MS_FIELD_NUMBER: _ClassVar[int]
    STRATEGY_FIELD_NUMBER: _ClassVar[int]
    GRAPH_VERSION_FIELD_NUMBER: _ClassVar[int]
    KEYFRAMES_FIELD_NUMBER: _ClassVar[int]
    LOOP_CLOSURES_FIELD_NUMBER: _ClassVar[int]
    MODE_FIELD_NUMBER: _ClassVar[int]
    LOCALIZATION_FIELD_NUMBER: _ClassVar[int]
    CONFIDENCE_FIELD_NUMBER: _ClassVar[int]
    CONFIDENCE_WINDOW_FIELD_NUMBER: _ClassVar[int]
    CAMERA_FIELD_NUMBER: _ClassVar[int]
    sensor_link: SensorLink
    sensor_address: str
    scan_age_ms: int
    imu_age_ms: int
    strategy: SlamStrategy
    graph_version: int
    keyframes: int
    loop_closures: int
    mode: SlamMode
    localization: LocalizationStatus
    confidence: ScanConfidence
    confidence_window: ConfidenceWindow
    camera: CameraStatus
    def __init__(self, sensor_link: _Optional[_Union[SensorLink, str]] = ..., sensor_address: _Optional[str] = ..., scan_age_ms: _Optional[int] = ..., imu_age_ms: _Optional[int] = ..., strategy: _Optional[_Union[SlamStrategy, str]] = ..., graph_version: _Optional[int] = ..., keyframes: _Optional[int] = ..., loop_closures: _Optional[int] = ..., mode: _Optional[_Union[SlamMode, str]] = ..., localization: _Optional[_Union[LocalizationStatus, _Mapping]] = ..., confidence: _Optional[_Union[ScanConfidence, _Mapping]] = ..., confidence_window: _Optional[_Union[ConfidenceWindow, _Mapping]] = ..., camera: _Optional[_Union[CameraStatus, _Mapping]] = ...) -> None: ...

class ScanConfidence(_message.Message):
    __slots__ = ("scan", "stamp_ns", "valid", "degenerate", "sigma_position_m", "sigma_position_axis", "sigma_rotation_rad", "sigma_rotation_axis", "sigma0_m", "translation_information", "translation_directions", "rotation_information", "rotation_directions", "sensor_covariance", "pose_covariance", "groups")
    SCAN_FIELD_NUMBER: _ClassVar[int]
    STAMP_NS_FIELD_NUMBER: _ClassVar[int]
    VALID_FIELD_NUMBER: _ClassVar[int]
    DEGENERATE_FIELD_NUMBER: _ClassVar[int]
    SIGMA_POSITION_M_FIELD_NUMBER: _ClassVar[int]
    SIGMA_POSITION_AXIS_FIELD_NUMBER: _ClassVar[int]
    SIGMA_ROTATION_RAD_FIELD_NUMBER: _ClassVar[int]
    SIGMA_ROTATION_AXIS_FIELD_NUMBER: _ClassVar[int]
    SIGMA0_M_FIELD_NUMBER: _ClassVar[int]
    TRANSLATION_INFORMATION_FIELD_NUMBER: _ClassVar[int]
    TRANSLATION_DIRECTIONS_FIELD_NUMBER: _ClassVar[int]
    ROTATION_INFORMATION_FIELD_NUMBER: _ClassVar[int]
    ROTATION_DIRECTIONS_FIELD_NUMBER: _ClassVar[int]
    SENSOR_COVARIANCE_FIELD_NUMBER: _ClassVar[int]
    POSE_COVARIANCE_FIELD_NUMBER: _ClassVar[int]
    GROUPS_FIELD_NUMBER: _ClassVar[int]
    scan: int
    stamp_ns: int
    valid: bool
    degenerate: bool
    sigma_position_m: float
    sigma_position_axis: _containers.RepeatedScalarFieldContainer[float]
    sigma_rotation_rad: float
    sigma_rotation_axis: _containers.RepeatedScalarFieldContainer[float]
    sigma0_m: float
    translation_information: _containers.RepeatedScalarFieldContainer[float]
    translation_directions: _containers.RepeatedScalarFieldContainer[float]
    rotation_information: _containers.RepeatedScalarFieldContainer[float]
    rotation_directions: _containers.RepeatedScalarFieldContainer[float]
    sensor_covariance: _containers.RepeatedScalarFieldContainer[float]
    pose_covariance: _containers.RepeatedScalarFieldContainer[float]
    groups: _containers.RepeatedCompositeFieldContainer[GroupConfidence]
    def __init__(self, scan: _Optional[int] = ..., stamp_ns: _Optional[int] = ..., valid: bool = ..., degenerate: bool = ..., sigma_position_m: _Optional[float] = ..., sigma_position_axis: _Optional[_Iterable[float]] = ..., sigma_rotation_rad: _Optional[float] = ..., sigma_rotation_axis: _Optional[_Iterable[float]] = ..., sigma0_m: _Optional[float] = ..., translation_information: _Optional[_Iterable[float]] = ..., translation_directions: _Optional[_Iterable[float]] = ..., rotation_information: _Optional[_Iterable[float]] = ..., rotation_directions: _Optional[_Iterable[float]] = ..., sensor_covariance: _Optional[_Iterable[float]] = ..., pose_covariance: _Optional[_Iterable[float]] = ..., groups: _Optional[_Iterable[_Union[GroupConfidence, _Mapping]]] = ...) -> None: ...

class GroupConfidence(_message.Message):
    __slots__ = ("name", "residuals", "share", "pose_share", "redundancy", "consistency", "translation_information", "translation_directions", "rotation_information", "rotation_directions")
    NAME_FIELD_NUMBER: _ClassVar[int]
    RESIDUALS_FIELD_NUMBER: _ClassVar[int]
    SHARE_FIELD_NUMBER: _ClassVar[int]
    POSE_SHARE_FIELD_NUMBER: _ClassVar[int]
    REDUNDANCY_FIELD_NUMBER: _ClassVar[int]
    CONSISTENCY_FIELD_NUMBER: _ClassVar[int]
    TRANSLATION_INFORMATION_FIELD_NUMBER: _ClassVar[int]
    TRANSLATION_DIRECTIONS_FIELD_NUMBER: _ClassVar[int]
    ROTATION_INFORMATION_FIELD_NUMBER: _ClassVar[int]
    ROTATION_DIRECTIONS_FIELD_NUMBER: _ClassVar[int]
    name: str
    residuals: int
    share: float
    pose_share: float
    redundancy: float
    consistency: float
    translation_information: _containers.RepeatedScalarFieldContainer[float]
    translation_directions: _containers.RepeatedScalarFieldContainer[float]
    rotation_information: _containers.RepeatedScalarFieldContainer[float]
    rotation_directions: _containers.RepeatedScalarFieldContainer[float]
    def __init__(self, name: _Optional[str] = ..., residuals: _Optional[int] = ..., share: _Optional[float] = ..., pose_share: _Optional[float] = ..., redundancy: _Optional[float] = ..., consistency: _Optional[float] = ..., translation_information: _Optional[_Iterable[float]] = ..., translation_directions: _Optional[_Iterable[float]] = ..., rotation_information: _Optional[_Iterable[float]] = ..., rotation_directions: _Optional[_Iterable[float]] = ...) -> None: ...

class ConfidenceWindow(_message.Message):
    __slots__ = ("first_scan", "last_scan", "scans", "valid", "degenerate", "sigma_position_median_m", "sigma_position_p90_m", "sigma_position_max_m", "sigma_rotation_median_rad", "sigma_rotation_p90_rad", "sigma_rotation_max_rad", "sigma0_median_m", "translation_localizability_min", "translation_localizability_min_scan", "rotation_localizability_min", "rotation_localizability_min_scan", "groups", "translation_localizability_gate", "rotation_localizability_gate", "weak_localizability_scans")
    FIRST_SCAN_FIELD_NUMBER: _ClassVar[int]
    LAST_SCAN_FIELD_NUMBER: _ClassVar[int]
    SCANS_FIELD_NUMBER: _ClassVar[int]
    VALID_FIELD_NUMBER: _ClassVar[int]
    DEGENERATE_FIELD_NUMBER: _ClassVar[int]
    SIGMA_POSITION_MEDIAN_M_FIELD_NUMBER: _ClassVar[int]
    SIGMA_POSITION_P90_M_FIELD_NUMBER: _ClassVar[int]
    SIGMA_POSITION_MAX_M_FIELD_NUMBER: _ClassVar[int]
    SIGMA_ROTATION_MEDIAN_RAD_FIELD_NUMBER: _ClassVar[int]
    SIGMA_ROTATION_P90_RAD_FIELD_NUMBER: _ClassVar[int]
    SIGMA_ROTATION_MAX_RAD_FIELD_NUMBER: _ClassVar[int]
    SIGMA0_MEDIAN_M_FIELD_NUMBER: _ClassVar[int]
    TRANSLATION_LOCALIZABILITY_MIN_FIELD_NUMBER: _ClassVar[int]
    TRANSLATION_LOCALIZABILITY_MIN_SCAN_FIELD_NUMBER: _ClassVar[int]
    ROTATION_LOCALIZABILITY_MIN_FIELD_NUMBER: _ClassVar[int]
    ROTATION_LOCALIZABILITY_MIN_SCAN_FIELD_NUMBER: _ClassVar[int]
    GROUPS_FIELD_NUMBER: _ClassVar[int]
    TRANSLATION_LOCALIZABILITY_GATE_FIELD_NUMBER: _ClassVar[int]
    ROTATION_LOCALIZABILITY_GATE_FIELD_NUMBER: _ClassVar[int]
    WEAK_LOCALIZABILITY_SCANS_FIELD_NUMBER: _ClassVar[int]
    first_scan: int
    last_scan: int
    scans: int
    valid: int
    degenerate: int
    sigma_position_median_m: float
    sigma_position_p90_m: float
    sigma_position_max_m: float
    sigma_rotation_median_rad: float
    sigma_rotation_p90_rad: float
    sigma_rotation_max_rad: float
    sigma0_median_m: float
    translation_localizability_min: float
    translation_localizability_min_scan: int
    rotation_localizability_min: float
    rotation_localizability_min_scan: int
    groups: _containers.RepeatedCompositeFieldContainer[GroupWindow]
    translation_localizability_gate: float
    rotation_localizability_gate: float
    weak_localizability_scans: int
    def __init__(self, first_scan: _Optional[int] = ..., last_scan: _Optional[int] = ..., scans: _Optional[int] = ..., valid: _Optional[int] = ..., degenerate: _Optional[int] = ..., sigma_position_median_m: _Optional[float] = ..., sigma_position_p90_m: _Optional[float] = ..., sigma_position_max_m: _Optional[float] = ..., sigma_rotation_median_rad: _Optional[float] = ..., sigma_rotation_p90_rad: _Optional[float] = ..., sigma_rotation_max_rad: _Optional[float] = ..., sigma0_median_m: _Optional[float] = ..., translation_localizability_min: _Optional[float] = ..., translation_localizability_min_scan: _Optional[int] = ..., rotation_localizability_min: _Optional[float] = ..., rotation_localizability_min_scan: _Optional[int] = ..., groups: _Optional[_Iterable[_Union[GroupWindow, _Mapping]]] = ..., translation_localizability_gate: _Optional[float] = ..., rotation_localizability_gate: _Optional[float] = ..., weak_localizability_scans: _Optional[int] = ...) -> None: ...

class GroupWindow(_message.Message):
    __slots__ = ("name", "pose_share_median", "pose_share_min", "consistency_median")
    NAME_FIELD_NUMBER: _ClassVar[int]
    POSE_SHARE_MEDIAN_FIELD_NUMBER: _ClassVar[int]
    POSE_SHARE_MIN_FIELD_NUMBER: _ClassVar[int]
    CONSISTENCY_MEDIAN_FIELD_NUMBER: _ClassVar[int]
    name: str
    pose_share_median: float
    pose_share_min: float
    consistency_median: float
    def __init__(self, name: _Optional[str] = ..., pose_share_median: _Optional[float] = ..., pose_share_min: _Optional[float] = ..., consistency_median: _Optional[float] = ...) -> None: ...

class SetPoseRequest(_message.Message):
    __slots__ = ("x", "y", "z", "heading", "position_sigma_m", "heading_sigma_rad")
    X_FIELD_NUMBER: _ClassVar[int]
    Y_FIELD_NUMBER: _ClassVar[int]
    Z_FIELD_NUMBER: _ClassVar[int]
    HEADING_FIELD_NUMBER: _ClassVar[int]
    POSITION_SIGMA_M_FIELD_NUMBER: _ClassVar[int]
    HEADING_SIGMA_RAD_FIELD_NUMBER: _ClassVar[int]
    x: float
    y: float
    z: float
    heading: float
    position_sigma_m: float
    heading_sigma_rad: float
    def __init__(self, x: _Optional[float] = ..., y: _Optional[float] = ..., z: _Optional[float] = ..., heading: _Optional[float] = ..., position_sigma_m: _Optional[float] = ..., heading_sigma_rad: _Optional[float] = ...) -> None: ...

class SetPoseReply(_message.Message):
    __slots__ = ("request_id",)
    REQUEST_ID_FIELD_NUMBER: _ClassVar[int]
    request_id: int
    def __init__(self, request_id: _Optional[int] = ...) -> None: ...

class SetModeRequest(_message.Message):
    __slots__ = ("mode",)
    MODE_FIELD_NUMBER: _ClassVar[int]
    mode: SlamMode
    def __init__(self, mode: _Optional[_Union[SlamMode, str]] = ...) -> None: ...

class SetModeReply(_message.Message):
    __slots__ = ("request_id",)
    REQUEST_ID_FIELD_NUMBER: _ClassVar[int]
    request_id: int
    def __init__(self, request_id: _Optional[int] = ...) -> None: ...
