// Follow modes, ported from client/follow.py (the Python SLAM viewer). The scene lives under one root
// group; following sets that root to A * F(t)^-1, where F(t) is the followed part of the sensor pose
// and A is fixed when the mode is chosen. The followed frame stays where it is on screen, the rest of
// the world moves around it, and the camera and its orbit controls are never touched: orbiting,
// panning, zooming and WASD keep working while following.
//
// Modes (rviz equivalents in brackets):
//  - Off: the root stays where it is (no jump when following stops).
//  - Position [Orbit view with a target frame]: the position only; the view keeps its orientation.
//  - Position + yaw [ThirdPersonFollower]: the position and the heading (yaw of the sensor's x axis
//    about the world z); roll and pitch of a hand-held sensor do not swing the view.
//  - Full pose: position and full attitude (first person).
//
// Transforms are [wxyz unit quaternion, position] pairs, p_parent = R p + t. Mslam's Euler angles
// (rx, ry, rz) are R = Rx Ry Rz (toAffine in src/slam/Transform.cc).

export type Quat = readonly [number, number, number, number];
export type Vec3 = readonly [number, number, number];
export type Transform = { q: Quat; p: Vec3 };

export type FollowMode = "off" | "position" | "position-yaw" | "full";

/** The mode a new start (load, reset, another recording) begins with. */
export const DEFAULT_FOLLOW: FollowMode = "position-yaw";

export const FOLLOW_MODES: readonly { mode: FollowMode; label: string }[] = [
  { mode: "off", label: "Off" },
  { mode: "position", label: "Position" },
  { mode: "position-yaw", label: "Position + yaw" },
  { mode: "full", label: "Full pose" },
];

export const IDENTITY: Transform = { q: [1, 0, 0, 0], p: [0, 0, 0] };

export function qmul(a: Quat, b: Quat): Quat {
  const [aw, ax, ay, az] = a;
  const [bw, bx, by, bz] = b;
  return [
    aw * bw - ax * bx - ay * by - az * bz,
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
  ];
}

export function qconj(q: Quat): Quat {
  return [q[0], -q[1], -q[2], -q[3]];
}

export function qnorm(q: Quat): Quat {
  const n = Math.hypot(q[0], q[1], q[2], q[3]);
  return [q[0] / n, q[1] / n, q[2] / n, q[3] / n];
}

/** v rotated by the unit quaternion q. */
export function qrot(q: Quat, v: Vec3): Vec3 {
  const [w, ux, uy, uz] = q;
  const [vx, vy, vz] = v;
  // t = 2 u x v; v + w t + u x t
  const tx = 2 * (uy * vz - uz * vy);
  const ty = 2 * (uz * vx - ux * vz);
  const tz = 2 * (ux * vy - uy * vx);
  return [
    vx + w * tx + (uy * tz - uz * ty),
    vy + w * ty + (uz * tx - ux * tz),
    vz + w * tz + (ux * ty - uy * tx),
  ];
}

/** Quaternion of mslam's Euler angles (rx, ry, rz), R = Rx Ry Rz. */
export function eulerToQuat(rx: number, ry: number, rz: number): Quat {
  const axis = (angle: number, x: number, y: number, z: number): Quat => {
    const s = Math.sin(0.5 * angle);
    return [Math.cos(0.5 * angle), x * s, y * s, z * s];
  };
  return qnorm(qmul(qmul(axis(rx, 1, 0, 0), axis(ry, 0, 1, 0)), axis(rz, 0, 0, 1)));
}

/** a * b. */
export function compose(a: Transform, b: Transform): Transform {
  const rotated = qrot(a.q, b.p);
  return { q: qnorm(qmul(a.q, b.q)), p: [a.p[0] + rotated[0], a.p[1] + rotated[1], a.p[2] + rotated[2]] };
}

export function inverse(a: Transform): Transform {
  const qi = qconj(qnorm(a.q));
  const rotated = qrot(qi, a.p);
  return { q: qi, p: [-rotated[0], -rotated[1], -rotated[2]] };
}

export function apply(a: Transform, p: Vec3): Vec3 {
  const rotated = qrot(a.q, p);
  return [a.p[0] + rotated[0], a.p[1] + rotated[1], a.p[2] + rotated[2]];
}

/** Yaw of the body x axis about the world z, or null when x is (nearly) vertical. */
export function heading(q: Quat): number | null {
  const x = qrot(q, [1, 0, 0]);
  if (Math.hypot(x[0], x[1]) < 1e-3) return null;
  return Math.atan2(x[1], x[0]);
}

export function yawQuat(yaw: number): Quat {
  return [Math.cos(0.5 * yaw), 0, 0, Math.sin(0.5 * yaw)];
}

/**
 * Camera for a first view of a followed sensor: `back` metres behind its heading (the x axis, horizontal)
 * and `up` metres above it, looking at it. When x is vertical the heading is taken as 0.
 */
export function followCameraSpot(sensor: Transform, back: number, up: number): { camera: Vec3; target: Vec3 } {
  const yaw = heading(sensor.q) ?? 0;
  const [x, y, z] = sensor.p;
  return {
    camera: [x - back * Math.cos(yaw), y - back * Math.sin(yaw), z + up],
    target: [x, y, z],
  };
}

/** The root transform for a stream of sensor poses and mode changes. */
export class FollowView {
  mode: FollowMode = "off";
  root: Transform = IDENTITY;
  private anchor: Transform = IDENTITY;
  private yaw = 0;

  private followed(pose: Transform): Transform {
    if (this.mode === "position") return { q: [1, 0, 0, 0], p: pose.p };
    if (this.mode === "position-yaw") {
      const h = heading(pose.q);
      if (h !== null) this.yaw = h;
      return { q: yawQuat(this.yaw), p: pose.p };
    }
    return { q: qnorm(pose.q), p: pose.p };
  }

  /** Back to the start: Off, with the world at its own place. */
  reset(): void {
    this.mode = "off";
    this.root = IDENTITY;
    this.anchor = IDENTITY;
    this.yaw = 0;
  }

  /** Switches mode at `pose` without moving anything on screen. */
  setMode(mode: FollowMode, pose: Transform): void {
    this.mode = mode;
    if (mode === "off") return;
    // A = root * F(t0), so root = A * F(t0)^-1 is unchanged now.
    this.anchor = compose(this.root, this.followed(pose));
  }

  /** The root transform for the latest pose. Unchanged in Off mode. */
  update(pose: Transform): Transform {
    if (this.mode !== "off") {
      this.root = compose(this.anchor, inverse(this.followed(pose)));
    }
    return this.root;
  }

  /** Where a world point is drawn. */
  onScreen(p: Vec3): Vec3 {
    return apply(this.root, p);
  }
}
