// Pure decisions of the demo's chrome (panel and stats overlay), kept out of main.ts so they can be tested.

/**
 * A small screen: a phone in portrait (narrow) or in landscape (short). The settings panel does not fit
 * beside the map there, and the stats overlay shows one line.
 */
export const SMALL_SCREEN_QUERY = "(max-width: 700px), (max-height: 500px)";
/** The primary pointer is a finger. The hints in demo.css use the same query. */
export const COARSE_POINTER_QUERY = "(pointer: coarse)";

export type PanelPreference = "collapsed" | "expanded";

export type ScreenKind = { smallScreen: boolean; coarsePointer: boolean };

/** What localStorage held: anything but the two known values is no preference. */
export function parsePanelPreference(raw: string | null): PanelPreference | null {
  return raw === "collapsed" || raw === "expanded" ? raw : null;
}

/**
 * Whether the settings panel starts collapsed. A choice the user made (and the page remembered) wins;
 * otherwise it starts collapsed on a small screen or a touch screen and expanded elsewhere.
 */
export function startsCollapsed(preference: PanelPreference | null, screen: ScreenKind): boolean {
  if (preference !== null) return preference === "collapsed";
  return screen.smallScreen || screen.coarsePointer;
}

export type CompactStats = { scansDone: number; scansTotal: number; simS: number; slamMs: number };

/** The one-line stats of a small screen, e.g. `scan 208/5954 · 9.9 s · 17 ms`. */
export function compactStatsLine(stats: CompactStats): string {
  const ms = stats.slamMs < 10 ? stats.slamMs.toFixed(1) : stats.slamMs.toFixed(0);
  return `scan ${stats.scansDone}/${stats.scansTotal} · ${stats.simS.toFixed(1)} s · ${ms} ms`;
}
