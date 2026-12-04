// Ported from client/tests/test_follow.py: the followed part of the pose stays still on screen, and
// nothing jumps when the mode changes.
import { describe, expect, it } from "vitest";
import {
  apply, compose, DEFAULT_FOLLOW, eulerToQuat, FollowView, followCameraSpot, heading, inverse, qrot, type Quat,
  type Transform, type Vec3,
} from "./follow";

function pose(x: number, y: number, z: number, roll = 0, pitch = 0, yaw = 0): Transform {
  return { q: eulerToQuat(roll, pitch, yaw), p: [x, y, z] };
}

/** A hand-held sensor walking a curve: moving, turning, rolling and pitching. */
function wiggle(k: number): Transform {
  const t = 0.05 * k;
  return pose(2 * Math.sin(t), 1.5 * t, 0.1 * Math.sin(3 * t), 0.2 * Math.sin(7 * t), 0.15 * Math.cos(5 * t), t);
}

function onScreenPose(view: FollowView, p: Transform): Transform {
  return compose(view.root, p);
}

/** The sensor axes in world coordinates: images of the basis vectors (for rotation comparisons). */
function axes(t: Transform): Vec3[] {
  return [apply({ q: t.q, p: [0, 0, 0] }, [1, 0, 0]), apply({ q: t.q, p: [0, 0, 0] }, [0, 1, 0]), apply({ q: t.q, p: [0, 0, 0] }, [0, 0, 1])];
}

const near = (a: readonly number[], b: readonly number[], eps: number) => {
  expect(a.length).toBe(b.length);
  a.forEach((v, i) => expect(Math.abs(v - b[i])).toBeLessThan(eps));
};

describe("FollowView", () => {
  it("off never moves the world", () => {
    const view = new FollowView();
    for (let k = 0; k < 20; k += 1) {
      const root = view.update(wiggle(k));
      near(root.q, [1, 0, 0, 0], 1e-12);
      near(root.p, [0, 0, 0], 1e-12);
    }
  });

  it("position keeps the sensor still and the view orientation", () => {
    const view = new FollowView();
    view.setMode("position", wiggle(0));
    const start = view.onScreen(wiggle(0).p);
    for (let k = 1; k < 50; k += 1) {
      const p = wiggle(k);
      const root = view.update(p);
      near(view.onScreen(p.p), start, 1e-12);
      near(root.q, [1, 0, 0, 0], 1e-12); // the world only translates
    }
  });

  it("position + yaw follows the heading but not roll and pitch", () => {
    const view = new FollowView();
    view.setMode("position-yaw", wiggle(0));
    const startHeading = heading(onScreenPose(view, wiggle(0)).q);
    for (let k = 1; k < 50; k += 1) {
      const p = wiggle(k);
      view.update(p);
      const screen = onScreenPose(view, p);
      near(screen.p, wiggle(0).p, 1e-12);
      expect(Math.abs((heading(screen.q) ?? NaN) - (startHeading ?? NaN))).toBeLessThan(1e-9);
      // The world stays upright: its z axis is drawn vertical.
      near(qrot(view.root.q, [0, 0, 1]), [0, 0, 1], 1e-12);
    }
  });

  it("full pose keeps the whole sensor frame still", () => {
    const view = new FollowView();
    view.setMode("full", wiggle(0));
    for (let k = 1; k < 50; k += 1) {
      const p = wiggle(k);
      view.update(p);
      const screen = onScreenPose(view, p);
      const a = axes(screen);
      const b = axes(wiggle(0));
      a.forEach((axis, i) => near(axis, b[i], 1e-12));
      near(screen.p, wiggle(0).p, 1e-12);
    }
  });

  it("switching modes never jumps", () => {
    const view = new FollowView();
    const modes = ["position", "off", "full", "position-yaw", "position"] as const;
    let k = 0;
    for (const mode of modes) {
      const before = view.update(wiggle(k));
      view.setMode(mode, wiggle(k));
      const after = view.update(wiggle(k));
      for (const p of [[0, 0, 0], [5, -3, 2], wiggle(k).p] as Vec3[]) {
        near(apply(after, p), apply(before, p), 1e-9);
      }
      for (let i = 0; i < 15; i += 1) {
        k += 1;
        view.update(wiggle(k));
      }
    }
  });

  it("off after following freezes the world", () => {
    const view = new FollowView();
    view.setMode("position-yaw", wiggle(0));
    const frozen = view.update(wiggle(10));
    view.setMode("off", wiggle(10));
    for (let k = 11; k < 30; k += 1) {
      const root = view.update(wiggle(k));
      near(root.p, frozen.p, 1e-12);
      near(root.q, frozen.q, 1e-12);
    }
  });

  it("a vertical sensor keeps the last heading", () => {
    const view = new FollowView();
    view.setMode("position-yaw", pose(0, 0, 0, 0, 0, 0.7));
    const root = view.update(pose(1, 0, 0, 0, 0, 0.7));
    const up = pose(1, 0, 0, 0, -Math.PI / 2, 0); // x axis straight up
    expect(heading(up.q)).toBeNull();
    near(view.update(up).q, root.q, 1e-12);
  });

  it("inverse composes to the identity", () => {
    const p = wiggle(7);
    const id = compose(p, inverse(p));
    expect(Math.abs(id.q[0])).toBeCloseTo(1, 12);
    near(id.p, [0, 0, 0], 1e-12);
  });
});

describe("quaternion helpers", () => {
  it("rotates by mslam's Euler convention R = Rx Ry Rz", () => {
    // Rz(pi/2) applied to x gives y; Rx(pi/2) applied to y gives z.
    const q: Quat = eulerToQuat(0, 0, Math.PI / 2);
    near(qrot(q, [1, 0, 0]), [0, 1, 0], 1e-12);
    near(qrot(eulerToQuat(Math.PI / 2, 0, 0), [0, 1, 0]), [0, 0, 1], 1e-12);
  });
});

describe("followCameraSpot", () => {
  it("puts the camera behind the heading and above the sensor, looking at it", () => {
    const sensor = pose(1, 2, 0.5, 0, 0, Math.PI / 2); // x axis along +y
    const spot = followCameraSpot(sensor, 3, 1.5);
    near(spot.target, [1, 2, 0.5], 1e-12);
    near(spot.camera, [1, 2 - 3, 0.5 + 1.5], 1e-12);
  });

  it("is 3 m back and 1.5 m up for a sensor heading along +x", () => {
    const spot = followCameraSpot(pose(0, 0, 0), 3, 1.5);
    near(spot.camera, [-3, 0, 1.5], 1e-12);
  });
});

describe("FollowView reset and default", () => {
  it("reset returns to Off with the world at its own place", () => {
    const view = new FollowView();
    view.setMode("full", wiggle(0));
    view.update(wiggle(30));
    view.reset();
    expect(view.mode).toBe("off");
    near(view.root.p, [0, 0, 0], 1e-12);
    near(view.root.q, [1, 0, 0, 0], 1e-12);
  });

  it("the default new start is Position + yaw", () => {
    expect(DEFAULT_FOLLOW).toBe("position-yaw");
  });
});
