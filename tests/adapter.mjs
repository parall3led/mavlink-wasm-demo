import assert from "node:assert/strict";
import { execFileSync } from "node:child_process";
import { readRecording } from "../trajectory-lab/model.mjs";

const csv = execFileSync("./build/csv_adapter", { encoding: "utf8" });
assert.deepEqual(readRecording(csv), [[10,0,0,0], [10.125,.1,-1,3], [10.25,.2,-2,6]]);
assert.throws(() => readRecording("timestamp,x,y,z\n10,0,,1"), /CSV position/);
console.log("C++ to browser CSV roundtrip passed");
