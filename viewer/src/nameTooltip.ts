const MARGIN = 8;
const GAP = 4;

type Size = { width: number; height: number };

/**
 * Top-left corner of a tooltip just below `anchor` and left-aligned with it,
 * kept inside the viewport; above the anchor when it does not fit below.
 */
export function placeTooltip(
  anchor: { left: number; top: number; bottom: number },
  tooltip: Size,
  viewport: Size,
): { left: number; top: number } {
  const left = Math.max(MARGIN, Math.min(anchor.left, viewport.width - MARGIN - tooltip.width));
  let top = anchor.bottom + GAP;
  if (top + tooltip.height > viewport.height - MARGIN) top = anchor.top - GAP - tooltip.height;
  return { left, top: Math.max(MARGIN, top) };
}

/**
 * One tooltip showing the full text of whichever cropped element is hovered. It
 * lives on `body`: the cards, the list and the panel all clip their content, and
 * the panel's `backdrop-filter` would capture even a fixed child.
 */
export class NameTooltip {
  private readonly element = document.createElement("div");
  private anchor: HTMLElement | null = null;

  constructor() {
    this.element.className = "name-tooltip";
    this.element.setAttribute("role", "tooltip");
    this.element.hidden = true;
    document.body.appendChild(this.element);
    // Capture: scroll events of the list and the panel do not bubble.
    window.addEventListener("scroll", () => this.hide(), { capture: true, passive: true });
    window.addEventListener("resize", () => this.hide());
  }

  attach(target: HTMLElement): void {
    target.addEventListener("pointerenter", () => this.show(target));
    target.addEventListener("pointerleave", () => this.hide());
  }

  /** Call before removing `root` from the page: removal fires no `pointerleave`. */
  release(root: Element): void {
    if (this.anchor && root.contains(this.anchor)) this.hide();
  }

  private show(target: HTMLElement): void {
    if (target.scrollWidth <= target.clientWidth) return;

    this.anchor = target;
    // Text, never markup: it is a file name.
    this.element.textContent = target.textContent;
    this.element.hidden = false;
    const { left, top } = placeTooltip(
      target.getBoundingClientRect(),
      this.element.getBoundingClientRect(),
      { width: document.documentElement.clientWidth, height: document.documentElement.clientHeight },
    );
    this.element.style.left = `${left}px`;
    this.element.style.top = `${top}px`;
  }

  private hide(): void {
    this.anchor = null;
    this.element.hidden = true;
  }
}
