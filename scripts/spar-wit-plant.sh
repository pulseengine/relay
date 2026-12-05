#!/usr/bin/env bash
# Planted-violation controls for scripts/spar-wit-check.rs (gate potency).
# Each plant runs on a temp copy of spar/ and wit/ and must exit 1 WITH its
# own message: a bare non-zero exit would also pass on a parse error or a
# missing tool, which is the vacuous case this exists to rule out.
# Usage: scripts/spar-wit-plant.sh <spar-wit-check binary> <spar binary>
set -u
SWC=$1; SPAR=$2
fresh() { P=$(mktemp -d "${RUNNER_TEMP:-$TMPDIR}/plant.XXXXXX"); cp -R spar wit "$P/"; echo "$P"; }
expect() { # name, dir, required message
  out=$("$SWC" --spar "$SPAR" --repo "$2" 2>&1); rc=$?
  if [ "$rc" -ne 1 ] || ! grep -qF "$3" <<<"$out"; then
    echo "::error::planted $1 not caught (exit $rc, wanted 1 with '$3')"; echo "$out" | tail -5; return 1
  fi
  echo "planted $1: caught (exit 1, '$3')"
}
ok=0
P=$(fresh); echo '// hand edit' >> "$P/wit/dronecan/node.wit"
expect wit-edit "$P" "drift: wit/dronecan/node.wit" || ok=1
P=$(fresh); grep -q 'status_out' "$P/spar/dronecan.aadl" || { echo "::error::model anchor status_out missing"; exit 1; }
sed -i.bak 's/status_out/status_report/g' "$P/spar/dronecan.aadl" && rm "$P/spar/dronecan.aadl.bak"
expect model-edit "$P" "drift: wit/dronecan/node.wit" || ok=1
P=$(fresh); printf 'package x:y;\n' > "$P/wit/stray.wit"
expect unlisted-wit "$P" "unlisted: wit/stray.wit" || ok=1
P=$(fresh); printf '\npackage Planted_Root\npublic\n  system S\n  end S;\n  system implementation S.I\n  end S.I;\nend Planted_Root;\n' > "$P/spar/planted.aadl"
expect ungated-root "$P" "ungated root: Planted_Root::S.I" || ok=1
P=$(fresh); sed -i.bak "s|^wit/falcon-flight/flight.wit\t.*|wit/falcon-flight/flight.wit|" "$P/wit/HANDWRITTEN.txt" && rm "$P/wit/HANDWRITTEN.txt.bak"
expect unblocked-entry "$P" "unblocked: wit/HANDWRITTEN.txt entry wit/falcon-flight/flight.wit" || ok=1
P=$(fresh); printf "package x:y;\n" > "$P/wit/stray.wit"; printf "wit/stray.wit\tblocked-by: spar#709\n" >> "$P/wit/HANDWRITTEN.txt"
expect grown-list "$P" "grown: wit/HANDWRITTEN.txt lists 26 files, over its ceiling of 25" || ok=1
exit $ok
