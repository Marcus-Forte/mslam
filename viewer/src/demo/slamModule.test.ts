import { describe as describeSuite, expect as expectValue, it as itCase } from "vitest";
import { describeError } from "./slamModule";

describeSuite("describeError", () => {
  itCase("explains an out-of-memory abort", () => {
    const result = describeError(new Error("RuntimeError: Aborted(OOM)"));
    expectValue(result.outOfMemory).toBe(true);
    expectValue(result.message).toContain("out of memory");
  });

  itCase("recognises an allocation failure from C++", () => {
    expectValue(describeError(new Error("std::bad_alloc")).outOfMemory).toBe(true);
  });

  itCase("passes other failures through", () => {
    const result = describeError(new Error("manifest: HTTP 404"));
    expectValue(result.outOfMemory).toBe(false);
    expectValue(result.message).toBe("manifest: HTTP 404");
  });
});
