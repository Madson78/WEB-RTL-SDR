#!/usr/bin/env python3
"""Generate dsp_profiles.h from app/src/main/dsp/profiles.json (Linux build)."""
import json
import math
import os
import sys

ROOT = os.path.dirname(os.path.abspath(__file__))
SRC = os.path.join(ROOT, "app", "src", "main", "dsp", "profiles.json")
OUT = sys.argv[1] if len(sys.argv) > 1 else os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "generated", "dsp_profiles.h")


def coefficients(count, cutoff, half_band):
    assert count % 2 == 1
    values = [0.0] * count
    for i in range(count // 2 + 1):
        position = i - count // 2
        if position == 0:
            sinc = 2.0 * cutoff
        elif half_band and position % 2 == 0:
            sinc = 0.0
        else:
            sinc = math.sin(2.0 * math.pi * cutoff * position) / (math.pi * position)
        window = (0.42
                  - 0.5 * math.cos(2.0 * math.pi * i / (count - 1))
                  + 0.08 * math.cos(4.0 * math.pi * i / (count - 1)))
        values[i] = sinc * window
        values[count - 1 - i] = values[i]
    total = sum(values)
    return [v / total for v in values]


def array(name, values):
    rows = []
    for i in range(0, len(values), 4):
        rows.append("    " + ", ".join(f"{v:.10e}f" for v in values[i:i + 4]))
    return ("inline constexpr std::array<float, %d> %s = {{\n" % (len(values), name)
            + ",\n".join(rows) + "\n}};\n")


def main():
    with open(SRC, encoding="utf-8") as fh:
        config = json.load(fh)
    rates = config["rates"]
    aa = config["antiAlias"]
    modes = sorted(config["modes"], key=lambda m: int(m["id"]))
    assert rates["iqHz"] == 12 * rates["channelHz"]
    assert rates["channelHz"] == 5 * rates["audioHz"]
    assert aa["halfBandTaps"] % 4 == 3
    assert [int(m["id"]) for m in modes] == list(range(len(modes)))
    for mode in modes:
        assert mode["bandwidthHz"] == 2 * mode["filterCutoffHz"]
    assert modes[0]["bandwidthHz"] == rates["channelHz"]

    entries = ",\n".join(
        f"    {{{m['id']}, {m['bandwidthHz']}, {m['offsetHz']}, {m['filterCutoffHz']}, "
        f"{m['inputCutoffHz']}, {m['minBandwidthHz']}, {m['maxBandwidthHz']}}}"
        for m in modes
    )
    text = f"""#pragma once
#include <array>
namespace DspProfiles {{
inline constexpr int iqRate = {rates['iqHz']};
inline constexpr int channelRate = {rates['channelHz']};
inline constexpr int audioRate = {rates['audioHz']};
struct Profile {{ int id, bandwidthHz, offsetHz, filterCutoffHz, inputCutoffHz, minBandwidthHz, maxBandwidthHz; }};
inline constexpr std::array<Profile, {len(modes)}> modes = {{{{
{entries}
}}}};
inline constexpr int passbandHz = {aa['passbandHz']};
inline constexpr int stopbandHz = {aa['stopbandHz']};
inline constexpr float minimumStopbandDb = {float(aa['minimumStopbandDb']):.1f}f;
inline constexpr float maximumRippleDb = {float(aa['maximumRippleDb']):.1f}f;
"""
    text += array("halfBand", coefficients(int(aa["halfBandTaps"]), 0.25, True))
    text += array(
        "postDecimationFilter",
        coefficients(
            int(aa["postTaps"]),
            float(aa["cutoffHz"]) / (float(rates["iqHz"]) / 2.0),
            False,
        ),
    )
    text += "}\n"
    os.makedirs(os.path.dirname(OUT), exist_ok=True)
    with open(OUT, "w", encoding="utf-8") as fh:
        fh.write(text)
    print(f"wrote {OUT}")


if __name__ == "__main__":
    main()
