// Screen-space bounds for the size of a point. three's size attenuation (`gl_PointSize = size * scale /
// -z`) keeps points at a constant world size, which is right at a distance but turns the points near the
// camera into squares of tens of pixels (a followed camera sits a few metres from the floor it looks at).
// Attenuation stays, so nearer points are still bigger; the result is clamped to [min, max] CSS pixels.

import type { IUniform, PointsMaterial, WebGLProgramParametersWithUniforms } from "three";

/** Size bounds in CSS pixels. */
export type PixelRange = { readonly min: number; readonly max: number };

/** Map points: a fine cloud at every distance. */
export const MAP_POINT_PX: PixelRange = { min: 1.25, max: 3.5 };
/** The red current scan, a little larger so it stays readable over the map. */
export const SCAN_POINT_PX: PixelRange = { min: 2, max: 5 };

/** Where the clamp goes: after three's attenuation, before the depth and clipping chunks. */
export const CLAMP_ANCHOR = "#include <logdepthbuf_vertex>";

/** The vertex shader of three's points material with the clamp injected. */
export function withPointSizeClamp(vertexShader: string): string {
  if (!vertexShader.includes(CLAMP_ANCHOR)) {
    throw new Error(`the points vertex shader has no "${CLAMP_ANCHOR}" to anchor the size clamp`);
  }
  return `uniform float uMinPointPx;\nuniform float uMaxPointPx;\n` +
    vertexShader.replace(CLAMP_ANCHOR, `gl_PointSize = clamp( gl_PointSize, uMinPointPx, uMaxPointPx );\n\t${CLAMP_ANCHOR}`);
}

/** gl_PointSize is in drawing-buffer pixels: CSS bounds times the renderer's pixel ratio. */
export function devicePixelBounds(range: PixelRange, pixelRatio: number): { min: number; max: number } {
  return { min: range.min * pixelRatio, max: range.max * pixelRatio };
}

/** The bounds of one material, shared with its shader by reference; `setPixelRatio` updates both. */
export class PointSizeLimits {
  readonly min: IUniform<number> = { value: 0 };
  readonly max: IUniform<number> = { value: 0 };

  constructor(private readonly range: PixelRange, pixelRatio = 1) {
    this.setPixelRatio(pixelRatio);
  }

  setPixelRatio(pixelRatio: number): void {
    const bounds = devicePixelBounds(this.range, pixelRatio);
    this.min.value = bounds.min;
    this.max.value = bounds.max;
  }

  /** Adds the clamp to a points shader being compiled (for a material that has other changes to make too). */
  install(shader: WebGLProgramParametersWithUniforms): void {
    shader.uniforms.uMinPointPx = this.min;
    shader.uniforms.uMaxPointPx = this.max;
    shader.vertexShader = withPointSizeClamp(shader.vertexShader);
  }

  /** Clamps the size of the points drawn with `material` (colours and attenuation are untouched). */
  apply(material: PointsMaterial): void {
    material.onBeforeCompile = (shader: WebGLProgramParametersWithUniforms) => this.install(shader);
  }
}
