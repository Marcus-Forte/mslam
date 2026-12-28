import type { NameTooltip } from "./nameTooltip";

export type ColorMode = "rgb" | "intensity" | "flat";

/** What a list entry shows of a cloud when it is made. */
export type CloudListState = {
  name: string;
  pointCount: number;
  visible: boolean;
  colorMode: ColorMode;
  /** null: the file has no such colours, so the mode cannot be chosen. */
  colorSources: Record<Exclude<ColorMode, "flat">, unknown>;
  flatColor: string;
  pointSize: number;
  hasNormals: boolean;
};

/** What the user does in a list entry; the owner of the cloud applies it. */
export type CloudListActions = {
  setVisible(visible: boolean): void;
  setColorMode(mode: ColorMode): void;
  setFlatColor(color: string): void;
  setPointSize(size: number): void;
  setNormalsVisible(visible: boolean): void;
  focus(): void;
  remove(): void;
};

/** Builds the cloud list's entry of one cloud; DOM only, no scene. */
export function createCloudListEntry(
  state: CloudListState,
  nameTooltip: NameTooltip,
  actions: CloudListActions,
): HTMLElement {
  const el = document.createElement("div");
  el.className = "cloud-entry";
  const colorOption = (mode: ColorMode, label: string): string => {
    const selected = state.colorMode === mode ? " selected" : "";
    const disabled = mode !== "flat" && !state.colorSources[mode] ? " disabled" : "";
    return `<option value="${mode}"${selected}${disabled}>${label}</option>`;
  };
  // Only for a cloud with normals; the arrows start hidden.
  const normalsRow = state.hasNormals
    ? `<label class="cloud-option-row cloud-switch-row">
          <span class="cloud-option-label">Normals</span>
          <input type="checkbox" role="switch" class="cloud-normals-switch" />
        </label>`
    : "";
  el.innerHTML = `
      <div class="cloud-header">
        <label class="cloud-visibility">
          <input type="checkbox" ${state.visible ? "checked" : ""} />
        </label>
        <span class="cloud-name"></span>
        <span class="cloud-points">${new Intl.NumberFormat().format(state.pointCount)} pts</span>
        <button class="cloud-btn cloud-focus" type="button" title="Focus camera">\u2295</button>
        <button class="cloud-btn cloud-remove" type="button" title="Remove">\u00d7</button>
      </div>
      <div class="cloud-options">
        <div class="cloud-option-row">
          <span class="cloud-option-label">Color</span>
          <select class="cloud-color-mode">
            ${colorOption("rgb", "RGB")}
            ${colorOption("intensity", "Intensity")}
            ${colorOption("flat", "Flat color")}
          </select>
          <input type="color" class="cloud-color-picker" value="${state.flatColor}" />
        </div>
        <div class="cloud-option-row">
          <span class="cloud-option-label">Size</span>
          <input type="range" class="cloud-size-slider" min="0.005" max="0.2" step="0.005" value="${state.pointSize}" />
          <output class="cloud-size-value">${state.pointSize.toFixed(3)}</output>
        </div>
        ${normalsRow}
      </div>
    `;

  // File names are untrusted: set them as text, never as markup.
  const nameEl = el.querySelector<HTMLElement>(".cloud-name")!;
  nameEl.textContent = state.name;
  nameTooltip.attach(nameEl);

  const checkbox = el.querySelector<HTMLInputElement>('input[type="checkbox"]')!;
  checkbox.addEventListener("change", () => actions.setVisible(checkbox.checked));

  const colorModeSelect = el.querySelector<HTMLSelectElement>(".cloud-color-mode")!;
  const colorPicker = el.querySelector<HTMLInputElement>(".cloud-color-picker")!;
  const showPickerFor = (mode: ColorMode): void => {
    colorPicker.style.display = mode === "flat" ? "" : "none";
  };
  showPickerFor(state.colorMode);
  colorModeSelect.addEventListener("change", () => {
    const mode = colorModeSelect.value as ColorMode;
    showPickerFor(mode);
    actions.setColorMode(mode);
  });
  colorPicker.addEventListener("input", () => actions.setFlatColor(colorPicker.value));

  const sizeSlider = el.querySelector<HTMLInputElement>(".cloud-size-slider")!;
  const sizeOutput = el.querySelector<HTMLOutputElement>(".cloud-size-value")!;
  sizeSlider.addEventListener("input", () => {
    const size = Number.parseFloat(sizeSlider.value);
    sizeOutput.textContent = size.toFixed(3);
    actions.setPointSize(size);
  });

  const normalsSwitch = el.querySelector<HTMLInputElement>(".cloud-normals-switch");
  normalsSwitch?.addEventListener("change", () => actions.setNormalsVisible(normalsSwitch.checked));

  el.querySelector(".cloud-focus")!.addEventListener("click", () => actions.focus());
  el.querySelector(".cloud-remove")!.addEventListener("click", () => actions.remove());

  return el;
}
