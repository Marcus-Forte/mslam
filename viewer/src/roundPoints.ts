/**
 * Cuts a point sprite, which is a square, to a disc: the fragment shader of a
 * PointsMaterial with a test on gl_PointCoord added, for its onBeforeCompile.
 * The caller keeps its own onBeforeCompile body, which three uses as the
 * program cache key.
 */
export function discardOutsideDisc(fragmentShader: string): string {
  return fragmentShader.replace(
    "void main() {",
    "void main() {\n  vec2 c = 2.0 * gl_PointCoord - 1.0;\n  if (dot(c, c) > 1.0) discard;",
  );
}
