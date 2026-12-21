#!/usr/bin/env bash
# Dress rehearsal of the no-mocap bench session: every protocol route, three
# repeats each, rendered by synth_d455 and run through the real OpenVINS
# replay, then scored by tools/bench.mjs with and without the known truth.
#
#   tools/rehearse.sh OPENVINS_BUILD_DIR CONFIG_DIR OUT_DIR [CONDITION...]
#
# OPENVINS_BUILD_DIR holds ov_msckf/ov_msckf_replay; CONFIG_DIR holds
# estimator_config.yaml and the two Kalibr files (for example
# open_vins/config/rs_d455). Conditions (default: all):
#   base     perfect calibration: still, loop20, loop50, line10, outage20
#   zupt     try_zupt on: still, loop20
#   rot2     camera-IMU rotation 2 degrees off its calibration: loop20, line10
#   pos3     camera-IMU translation 3 cm off: loop20, line10
#   td10     camera-IMU time offset 10 ms off: loop20, line10
#   focal3   focal length 3% off: loop20, line10
#   mark     a 50 m loop that stops 3 s on a mark halfway round: loop50
#   cover    20 m loops with the lens covered for 5 s and for 10 s: outage20_5s, outage20_10s
set -euo pipefail
build="${1:?OpenVINS build directory}" config="${2:?config directory}" out="${3:?output directory}"
shift 3
if [[ $# -gt 0 ]]; then conditions=("$@"); else conditions=(base zupt rot2 pos3 td10 focal3 mark cover); fi
letters=(_ a b c d e f g h i)
here="$(cd "$(dirname "$0")/.." && pwd)"
replay="$build/ov_msckf/ov_msckf_replay"
synth="$here/build/synth_d455"
[[ -x "$replay" ]] || { echo "no replay at $replay" >&2; exit 1; }
[[ -x "$synth" ]] || make -C "$here" build/synth_d455 >/dev/null
grep -q '^init_static_gravity_max_angle' "$config/estimator_config.yaml" ||
  echo "warning: $config/estimator_config.yaml has no init_static_gravity_max_angle; an upright D455 will not initialize" >&2

run() {  # condition route length seed [synth options...]
  local condition=$1 route=$2 length=$3 seed=$4; shift 4
  local dir="$out/$condition" name
  case $route in
    still) name="still" ;;
    line) name="line$length" ;;
    loop) name="loop$length" ;;
    outage) name="outage$length" ;;
  esac
  name="${name}${tag:-}_${letters[$seed]}"
  local cfg="$config"
  if [[ $condition == zupt ]]; then
    cfg="$dir/config"; mkdir -p "$cfg"; cp "$config"/*.yaml "$cfg/"
    sed -i.bak 's/^try_zupt: false/try_zupt: true/' "$cfg/estimator_config.yaml"
  fi
  mkdir -p "$dir"
  "$synth" --imucam "$config/kalibr_imucam_chain.yaml" --imu "$config/kalibr_imu_chain.yaml" \
    --config "$config/estimator_config.yaml" --route "$route" --length "$length" --seed "$seed" \
    --truth "$dir/${name}_truth.tum" "$@" 2> "$dir/${name}.json" |
    "$replay" "$cfg/estimator_config.yaml" > "$dir/${name}.ovvr" 2> "$dir/${name}.log" || true
  echo "$condition/$name"
}

for condition in "${conditions[@]}"; do
  for seed in 1 2 3; do
    case $condition in
      base)
        run base still 0 $seed; run base loop 20 $seed; run base loop 50 $seed
        run base line 10 $seed; run base outage 20 $seed ;;
      zupt) run zupt still 0 $seed; run zupt loop 20 $seed ;;
      rot2) run rot2 loop 20 $seed --rotation-error-deg 2; run rot2 line 10 $seed --rotation-error-deg 2 ;;
      pos3) run pos3 loop 20 $seed --position-error-cm 3; run pos3 line 10 $seed --position-error-cm 3 ;;
      td10) run td10 loop 20 $seed --time-error-ms 10; run td10 line 10 $seed --time-error-ms 10 ;;
      focal3) run focal3 loop 20 $seed --focal-error-pct 3; run focal3 line 10 $seed --focal-error-pct 3 ;;
      mark) run mark loop 50 $seed --pause 3 ;;
      cover) tag=_5s run cover outage 20 $seed --cover 5; tag=_10s run cover outage 20 $seed --cover 10 ;;
      *) echo "unknown condition $condition" >&2; exit 2 ;;
    esac
  done
  marks=()
  for json in "$out/$condition"/*.json; do  # the generator reports the true mark distance
    mark=$(node -e 'const j = JSON.parse(require("fs").readFileSync(process.argv[1])); if (j.mark > 0) console.log(j.mark)' "$json")
    [[ -n $mark ]] && marks=(--mark "$(basename "$json" .json | sed -E 's/[_-]([a-z]|[0-9]{1,2})$//')=$mark")
  done
  node "$here/tools/bench.mjs" --imu "$config/kalibr_imu_chain.yaml" --truth _truth.tum "${marks[@]}" \
    --calibration "$condition" "$out/$condition"/*.ovvr > "$out/$condition/bench.md" || true
done
