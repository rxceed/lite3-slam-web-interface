export interface AppSettings {
  rosbridgeUrl: string;
  sshHost: string;
  sshPort: number;
}

export interface SessionCredentials {
  username: string;
  password: string;
}

export interface PointCloudTopicConfig {
  topic: string;
  label: string;
  channel: "intensity" | "z";
  transformer: "Intensity" | "FlatColor" | "CoolGradient" | "WarmGradient";
  flatColor?: [number, number, number];
  autocompute: boolean;
  min: number;
  max: number;
  sizeM: number;
  sizePx: number;
  queueSize: number;
}

export interface LogEntry {
  id: string;
  timestamp: string;
  level: "info" | "warn" | "error" | "action";
  message: string;
}

export const FIXED_FRAME = "map";
export const BACKGROUND_COLOR = 0x303030;
export const DEFAULT_MAP_SAVE_PATH = "/home/ysc/lite_cog/system/map";
export const DEFAULT_NAV_LOG_DIR = "$HOME/robodog_ano/logs";
export const DEFAULT_NAV_SCRIPT_PATH =
  "~/lite_cog/system/scripts/nav/start_nav_map_tes_tf.sh";

export type SlamActionId =
  | "start-slam"
  | "create-gridmap"
  | "save-map"
  | "stop-slam"
  | "start-nav"
  | "stop-nav";

export interface RobotPose {
  x: number;
  y: number;
  z: number;
  qx: number;
  qy: number;
  qz: number;
  qw: number;
  yaw: number;
  source: string;
}

export const INITIAL_VIEW = {
  distance: 48.87110137939453,
  pitch: 0.8453980088233948,
  yaw: 0.7703980207443237,
  focalPoint: [0, 0, 0] as [number, number, number],
};

export const GRID_CONFIG = {
  cellSize: 10,
  planeCellCount: 50,
  alpha: 0.5,
  color: 0xa0a0a4,
};

export const TF_FRAMES = [
  "map",
  "odom",
  "base_link",
  "velodyne",
  "keyframe",
] as const;

export type TfFrameName = (typeof TF_FRAMES)[number];

export const POINTCLOUD_TOPICS: PointCloudTopicConfig[] = [
  {
    topic: "/velodyne_points",
    label: "Velodyne Points",
    channel: "intensity",
    transformer: "Intensity",
    autocompute: true,
    min: 0,
    max: 251,
    sizeM: 0.01,
    sizePx: 3,
    queueSize: 10,
  },
  {
    topic: "/floor_detection/floor_points",
    label: "Floor Points",
    channel: "intensity",
    transformer: "FlatColor",
    flatColor: [59 / 255, 0, 1],
    autocompute: true,
    min: 1,
    max: 104,
    sizeM: 0.15,
    sizePx: 3,
    queueSize: 10,
  },
  {
    topic: "/hdl_graph_slam/map_points",
    label: "Map Points",
    channel: "z",
    transformer: "Intensity",
    autocompute: false,
    min: -1,
    max: 2,
    sizeM: 0.1,
    sizePx: 3,
    queueSize: 1,
  },
  {
    topic: "/filtered_points",
    label: "Filtered Points",
    channel: "intensity",
    transformer: "Intensity",
    autocompute: true,
    min: 0,
    max: 251,
    sizeM: 0.01,
    sizePx: 3,
    queueSize: 10,
  },
];

export const LOCALIZATION_POINTCLOUD_TOPICS: PointCloudTopicConfig[] = [
  {
    topic: "/globalmap",
    label: "Global Map (/globalmap)",
    channel: "z",
    transformer: "CoolGradient",
    autocompute: true,
    min: -1,
    max: 3,
    sizeM: 0.1,
    sizePx: 3,
    queueSize: 1,
  },
  {
    topic: "/aligned_points",
    label: "Aligned Points (/aligned_points)",
    channel: "z",
    transformer: "WarmGradient",
    autocompute: true,
    min: -1,
    max: 3,
    sizeM: 0.05,
    sizePx: 4,
    queueSize: 5,
  },
  {
    topic: "/velodyne_points",
    label: "Velodyne Points (/velodyne_points)",
    channel: "intensity",
    transformer: "Intensity",
    autocompute: true,
    min: 0,
    max: 251,
    sizeM: 0.01,
    sizePx: 2,
    queueSize: 5,
  },
];

export const MARKER_TOPIC = "/hdl_graph_slam/markers";

export const MARKER_NAMESPACES = [
  "edges",
  "imu",
  "loop_close_radius",
  "nodes",
] as const;

export type MarkerNamespace = (typeof MARKER_NAMESPACES)[number];

export interface DisplayState {
  grid: boolean;
  gridmap2d: boolean;
  tf: {
    enabled: boolean;
    showAxes: boolean;
    showArrows: boolean;
    showNames: boolean;
    frames: Record<string, boolean>;
  };
  pointClouds: Record<string, boolean>;
  markers: {
    enabled: boolean;
    namespaces: Record<string, boolean>;
  };
}

export function createDefaultDisplayState(): DisplayState {
  const frames: Record<string, boolean> = {};
  for (const frame of TF_FRAMES) {
    frames[frame] = true;
  }

  const pointClouds: Record<string, boolean> = {};
  for (const pc of POINTCLOUD_TOPICS) {
    pointClouds[pc.topic] = true;
  }

  const namespaces: Record<string, boolean> = {};
  for (const ns of MARKER_NAMESPACES) {
    namespaces[ns] = true;
  }

  return {
    grid: true,
    gridmap2d: true,
    tf: {
      enabled: true,
      showAxes: true,
      showArrows: true,
      showNames: true,
      frames,
    },
    pointClouds,
    markers: {
      enabled: true,
      namespaces,
    },
  };
}
