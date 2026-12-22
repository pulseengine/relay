#!/usr/bin/env bash
# The two-commit rule against planted cases, in a throwaway repository.
set -euo pipefail
RULE="$(cd "$(dirname "$0")" && pwd)/check-verification-independence.sh"
T=$(mktemp -d "${TMPDIR:-/tmp}/two-commit.XXXXXX"); trap 'rm -rf "$T" "$T.out"' EXIT; cd "$T"
git init -q -b main .
c() { git add -A; git -c user.name=t -c user.email=t@example.invalid -c commit.gpgsign=false -c core.hooksPath=/dev/null commit -qm "$1"; }
mkdir -p crates/a artifacts
echo 'fn a() {}' > crates/a/lib.rs; echo '    status: implemented' > artifacts/a.yaml; c base
fails=0
want() { # <name> <exit code> <base>
    local rc=0; bash "$RULE" "$3" > "$T.out" 2>&1 || rc=$?
    if [ "$rc" = "$2" ]; then echo "ok    $1"; else echo "FAIL  $1: exit $rc, expected $2"; sed 's/^/      /' "$T.out"; fails=1; fi
}
git checkout -q -b code main;     echo 'fn b() {}' >> crates/a/lib.rs; c code;              want "code only" 0 main
git checkout -q -b promote main;  echo '    status: verified' > artifacts/a.yaml; c promote; want "promotion only" 0 main
git checkout -q -b both code;     echo '    status: verified  # why' > artifacts/a.yaml; c both; want "code and promotion" 1 main
git checkout -q --orphan apart;   echo 'fn c() {}' >> crates/a/lib.rs; c apart;             want "no common commit" 2 main
want "a base that is not in the checkout" 2 0123456789012345678901234567890123456789
git checkout -q main; mkdir scripts; L=scripts/evidence-without-table.txt
git checkout -q -b first;         printf '# note\nFV-A\nFV-B\n' > $L; c first;              want "the list is new" 0 main
git checkout -q -b shorter first; printf '# other note\nFV-B\n' > $L; c shorter;           want "a name leaves the list" 0 first
git checkout -q -b gone first;    git rm -q $L; c gone;                                     want "the list is removed" 0 first
git checkout -q -b longer first;  echo 'FV-C  # why' >> $L; c longer;                       want "a name is added" 1 first
git checkout -q -b swap first;    printf 'FV-A\nFV-C\n' > $L; c swap;                      want "a name is exchanged" 1 first
exit $fails
