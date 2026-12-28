import {
  Float32BufferAttribute,
  InstancedBufferAttribute,
  InstancedBufferGeometry,
  LineSegments,
  ShaderMaterial,
} from "three";

export type NormalArrows = LineSegments<InstancedBufferGeometry, ShaderMaterial>;

/** In metres. */
export const ARROW_LENGTH = 0.05;

// One arrow as three segments, in units of its length: x along the normal, y to
// the side. The shaft, then the two strokes of the head.
const ARROW = [
  [0, 0], [1, 0],
  [1, 0], [0.75, 0.12],
  [1, 0], [0.75, -0.12],
];

// A normal's sign means nothing, so it is turned towards the camera, and the
// head opens across the line of sight. A 0 0 0 normal puts all six vertices on
// the point, which draws nothing; end-on there is no side, hence no normalize().
const vertexShader = /* glsl */ `
uniform float uLength;
attribute vec3 arrowPoint;
attribute vec3 arrowNormal;

void main() {
  vec3 base = (modelMatrix * vec4(arrowPoint, 1.0)).xyz;
  vec3 toCamera = cameraPosition - base;
  vec3 direction = mat3(modelMatrix) * arrowNormal;
  if (dot(direction, toCamera) < 0.0) direction = -direction;
  vec3 side = cross(direction, toCamera);
  float sideLength = length(side);
  side = sideLength > 0.0 ? side / sideLength : vec3(0.0);
  vec3 vertex = base + uLength * (position.x * direction + position.y * side);
  gl_Position = projectionMatrix * viewMatrix * vec4(vertex, 1.0);
}
`;

// Green, with no colour space conversion: the same with EDL on and off.
const fragmentShader = /* glsl */ `
void main() {
  gl_FragColor = vec4(0.0, 0.65, 0.2, 1.0);
}
`;

/**
 * An arrow of ARROW_LENGTH along the normal of every point. Both arrays hold 3
 * values per point, the normals unit or 0 0 0, and are used as they are, not
 * copied.
 */
export function createNormalArrows(positions: Float32Array, normals: Float32Array): NormalArrows {
  const geometry = new InstancedBufferGeometry();
  const vertices = ARROW.flatMap(([along, side]) => [along, side, 0]);
  geometry.setAttribute("position", new Float32BufferAttribute(vertices, 3));
  geometry.setAttribute("arrowPoint", new InstancedBufferAttribute(positions, 3));
  geometry.setAttribute("arrowNormal", new InstancedBufferAttribute(normals, 3));
  geometry.instanceCount = positions.length / 3;

  const material = new ShaderMaterial({
    uniforms: { uLength: { value: ARROW_LENGTH } },
    vertexShader,
    fragmentShader,
    // The EDL pass shades by depth: an arrow that wrote its own would get a dark
    // halo around it, which buries the points. Arrows are still hidden by
    // points, as they are drawn after all of them.
    depthWrite: false,
  });

  const arrows: NormalArrows = new LineSegments(geometry, material);
  arrows.renderOrder = 1;
  // The geometry's bounds are those of one arrow at the origin.
  arrows.frustumCulled = false;
  return arrows;
}
