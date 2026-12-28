// GZ-10 v1 accepts exactly one disconnected reference capture.
function accepts(config, replay) {
  const profile = {
    "profile": "gz10-static-v1",
    "source": "synthetic",
    "world": "ENU",
    "body": "FLU",
    "rotors": [
      "front-left",
      "front-right",
      "rear-left",
      "rear-right"
    ],
    "position_unit": "m",
    "time_unit": "ns",
    "step_ns": 1000000
  };
  const record = step => JSON.stringify({
    version: 1, source: profile.source, session: "static-01",
    config_blob: "cf1bd1eef9ef089e68bbc3267e2503ba6160e350",
    step, time_ns: step * profile.step_ns, valid: true, position_enu_m: [1, 2, 0]
  });
  return config === JSON.stringify(profile, null, 2) + "\n" &&
    replay === [record(0), record(1), ""].join("\n");
}

function check(config, replay) {
  if (!accepts(config, replay)) throw Error("reference rejected");
  const cases = [
    [config.replace('"m"', '"cm"'), replay],
    [config.replace("ENU", "NED"), replay],
    [config.replace("FLU", "FRD"), replay],
    [config.replace("rear-left", "rear-right"), replay],
    ...[
      ['"version":1', '"version":2'], ["synthetic", "unknown"],
      ["static-01", "other"], ['config_blob":"cf', 'config_blob":"00'],
      ['"step":1', '"step":2'], ["1000000", "999999"],
      ["true", "false"], ['"valid":true,', ""], ["true", 'true,"valid":true'],
      ["[1,2,0]", "[1e999,2,0]"], ["[1,2,0]", "[2,1,0]"],
      ["true", 'true,"extra":0']
    ].map(([from, to]) => [config, replay.replace(from, to)]),
    [config, replay.split("\n")[0] + "\n"],
    [config, replay + replay],
    [config, replay.trim().split("\n").reverse().join("\n") + "\n"]
  ];
  cases.forEach(([profile, trace], i) => {
    if (accepts(profile, trace)) throw Error("accepted mutation " + i);
  });
  return {accepted: 1, rejected: cases.length};
}

if (typeof module !== "undefined") {
  module.exports = {accepts, check};
  if (require.main === module) {
    const read = name => require("node:fs").readFileSync(__dirname + "/" + name, "utf8");
    console.log(check(read("profile.json"), read("reference.jsonl")));
  }
}
