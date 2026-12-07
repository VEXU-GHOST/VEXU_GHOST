#!/bin/bash
# Report-only lint of files changed since <base-ref>: scripts/ci/lint.sh [base-ref]
# Runs uncrustify (repo uncrustify.cfg) on changed C/C++ files and colcon lint on
# changed packages. Writes ci_results/lint.md and always exits 0.
source "$(dirname "$0")/common.sh"
source_ros
cd "$VEXU_HOME"

BASE="${1:-origin/develop}"
report="$CI_RESULTS/lint.md"
: > "$report"

if ! git rev-parse --verify -q "$BASE" >/dev/null; then
    echo "Base ref $BASE not found; linting nothing." | tee -a "$report"
    write_status lint skip "base ref $BASE not found"
    exit 0
fi

# --no-renames + deletions so packages that only lose files are still linted.
mapfile -t changed < <(git diff --name-only --no-renames "$(git merge-base "$BASE" HEAD)" HEAD -- \
    ':!09_External' ':!**/src/shared/**' ':!02_V5/ghost_pros/include/display/**' \
    ':!02_V5/ghost_pros/include/pros/**' ':!02_V5/ghost_pros/include/okapi/**')

cpp=()
for f in "${changed[@]}"; do
    [[ "$f" =~ \.(c|cc|cpp|h|hh|hpp)$ ]] && [ -f "$f" ] && cpp+=("$f")
done

uncrustify_issues=0
{
    echo "#### uncrustify (${#cpp[@]} changed C/C++ files)"
    for f in "${cpp[@]}"; do
        if ! uncrustify -q -c uncrustify.cfg --check "$f" >/dev/null 2>&1; then
            echo "- \`$f\` needs formatting"
            uncrustify_issues=$((uncrustify_issues + 1))
        fi
    done
    [ $uncrustify_issues -eq 0 ] && echo "No formatting issues."
    echo
} >> "$report"

# Packages whose directory contains a changed file.
mapfile -t pkgs < <(colcon list --paths-only 2>/dev/null | while read -r p; do
    rel="${p#"$VEXU_HOME"/}"
    for f in "${changed[@]}"; do
        if [[ "$f" == "$rel/"* ]]; then colcon list --paths "$p" --names-only 2>/dev/null; break; fi
    done
done | sort -u)

lint_pkgs=()
for p in "${pkgs[@]}"; do
    [[ " ${CI_SKIP_PACKAGES[*]} " =~ " $p " ]] || lint_pkgs+=("$p")
done

colcon_issues=0
colcon_failed=0
{
    echo "#### colcon lint (${#lint_pkgs[@]} changed packages)"
    if [ ${#lint_pkgs[@]} -gt 0 ]; then
        out=$(colcon lint --packages-select "${lint_pkgs[@]}" 2>&1)
        if echo "$out" | grep -q 'colcon ERROR'; then
            echo "colcon lint could not run (is the workspace built and sourced?):"
            echo '```'
            echo "$out" | grep 'colcon ERROR' | head -5
            echo '```'
            out=""
            colcon_failed=1
        fi
        if [ -n "$out" ]; then
            colcon_issues=$(echo "$out" | grep -c '^\[')
            echo '```'
            echo "$out" | head -100
            echo '```'
        fi
    fi
    [ "$colcon_issues" -eq 0 ] && [ $colcon_failed -eq 0 ] && echo "No colcon lint findings."
} >> "$report"

cat "$report"
total=$((uncrustify_issues + colcon_issues))
if [ $colcon_failed -ne 0 ]; then
    write_status lint warn "colcon lint could not run; $uncrustify_issues files need formatting"
elif [ $total -eq 0 ]; then
    write_status lint pass
else
    write_status lint warn "$uncrustify_issues files need formatting, $colcon_issues colcon lint findings"
fi
exit 0
