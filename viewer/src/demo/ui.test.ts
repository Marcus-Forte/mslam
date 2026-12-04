import { describe, expect, it } from "vitest";
import { compactStatsLine, parsePanelPreference, startsCollapsed } from "./ui";

const desktop = { smallScreen: false, coarsePointer: false };

describe("parsePanelPreference", () => {
  it("accepts the two stored values and nothing else", () => {
    expect(parsePanelPreference("collapsed")).toBe("collapsed");
    expect(parsePanelPreference("expanded")).toBe("expanded");
    expect(parsePanelPreference(null)).toBeNull();
    expect(parsePanelPreference("")).toBeNull();
    expect(parsePanelPreference("open")).toBeNull();
  });
});

describe("startsCollapsed", () => {
  it("is expanded on a desktop and collapsed on a small or touch screen", () => {
    expect(startsCollapsed(null, desktop)).toBe(false);
    expect(startsCollapsed(null, { smallScreen: true, coarsePointer: false })).toBe(true);
    expect(startsCollapsed(null, { smallScreen: false, coarsePointer: true })).toBe(true);
    expect(startsCollapsed(null, { smallScreen: true, coarsePointer: true })).toBe(true);
  });

  it("lets the user's choice win over the default, both ways", () => {
    expect(startsCollapsed("expanded", { smallScreen: true, coarsePointer: true })).toBe(false);
    expect(startsCollapsed("collapsed", desktop)).toBe(true);
  });
});

describe("compactStatsLine", () => {
  it("formats scan, replay time and the last SLAM time", () => {
    expect(compactStatsLine({ scansDone: 208, scansTotal: 5954, simS: 9.94, slamMs: 17.3 })).toBe("scan 208/5954 · 9.9 s · 17 ms");
  });

  it("keeps a decimal below 10 ms, where whole milliseconds hide the change", () => {
    expect(compactStatsLine({ scansDone: 0, scansTotal: 1129, simS: 0, slamMs: 2.44 })).toBe("scan 0/1129 · 0.0 s · 2.4 ms");
  });
});
