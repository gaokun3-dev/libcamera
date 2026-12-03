#!/usr/bin/env bash
#
# Regenerate generated/, which Android.bp uses: Soong does not run meson.
#
#   bash gaokun3/gen-android-sources.sh
#
# Run it on a clean worktree after committing a change, and commit generated/
# separately. Control and property definitions, mojom files and IPA interfaces
# change the generated sources; the version string in generated/src/version.cpp
# follows the last commit. Do not edit generated/ by hand.
#
# Output:
#   generated/src/{control_ids,property_ids,version,ipa_pub_key,qcom-ife_ipa_proxy}.cpp
#   generated/include/libcamera/**    generated headers
#   generated/include/config.h        copy of gaokun3/config.h
#
# meson sets up the generators (the IPA proxy needs the mojom code generator
# and its templates); only the custom targets that produce these files are
# built, not libcamera itself.
#
# Requires meson, ninja, pkg-config, git, python3 with ply, yaml and jinja2,
# and libyaml (pkg-config name yaml-0.1). openssl is needed only to generate
# ipa_pub_key.cpp the first time: its key is random, and since HAVE_IPA_PUBKEY
# is not defined it is not compiled, so the committed one is kept.

set -uo pipefail

TREE="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
GEN="$TREE/generated"
BUILD="$(mktemp -d "${TMPDIR:-/tmp}/libcamera-gen.XXXXXX")"
# meson setup leaves subprojects/.wraplock in the source tree.
WRAPLOCK="$TREE/subprojects/.wraplock"
[ -e "$WRAPLOCK" ] && KEEP_WRAPLOCK=1 || KEEP_WRAPLOCK=0
cleanup() { rm -rf "$BUILD"; [ "$KEEP_WRAPLOCK" = 1 ] || rm -f "$WRAPLOCK"; }
trap cleanup EXIT

fail=0
ok()  { echo "  ok: $*"; }
bad() { echo "  error: $*"; fail=1; }
die() { echo "error: $*" >&2; exit 1; }

echo "Checking prerequisites"
for t in meson ninja python3 pkg-config git; do
	command -v "$t" >/dev/null 2>&1 || bad "$t not found"
done
for m in ply yaml jinja2; do
	python3 -c "import $m" 2>/dev/null || bad "python3 module $m not found"
done
pkg-config --exists yaml-0.1 2>/dev/null || bad "libyaml (yaml-0.1) not found"
[ -d "$TREE/src/ipa/qcom-ife" ] || bad "src/ipa/qcom-ife not found"
[ -f "$TREE/gaokun3/config.h" ] || bad "gaokun3/config.h not found"
[ -z "$(git -C "$TREE" status --porcelain 2>/dev/null)" ] ||
	bad "the worktree has uncommitted changes (the version string would be marked dirty)"
[ "$fail" = 0 ] || die "prerequisites not met"

echo "Configuring meson"
# Only what is needed to set up the generators. Option types matter:
# documentation, v4l2, gstreamer, cam, qcam and pycamera are features,
# test is a boolean, pipelines and ipas are arrays.
meson setup "$BUILD" "$TREE" \
	-Dtest=false -Ddocumentation=disabled \
	-Dv4l2=disabled -Dgstreamer=disabled \
	-Dcam=disabled -Dqcam=disabled -Dpycamera=disabled \
	-Dpipelines=qcom-ife -Dipas=qcom-ife \
	> "$BUILD/setup.log" 2>&1 || {
	tail -25 "$BUILD/setup.log"
	die "meson setup failed"
}

# ninja needs the output paths of the custom targets, relative to the build
# directory, not the meson target names.
meson introspect --targets "$BUILD" > "$BUILD/targets.json" 2>/dev/null ||
	die "meson introspect failed"
python3 - "$BUILD/targets.json" <<'PY' > "$BUILD/gen_targets.txt"
import json, re, sys
want_exact = {
    # Sources listed in Android.bp
    "control_ids.cpp", "property_ids.cpp", "version.cpp",
    "ipa_pub_key.cpp", "qcom-ife_ipa_proxy.cpp",
    # Headers, including the libcamera.h umbrella header and tracepoints.h
    "control_ids.h", "property_ids.h", "formats.h", "version.h",
    "libcamera.h", "tracepoints.h",
}
want_re = re.compile(r".*(_ipa_interface|_ipa_serializer|_ipa_proxy)\.h$")
seen = set()
for t in json.load(open(sys.argv[1])):
    filenames = t.get("filename") or []
    if isinstance(filenames, str):
        filenames = [filenames]
    for f in filenames:
        base = f.split("/")[-1]
        if (base in want_exact or want_re.match(base)) and f not in seen:
            seen.add(f)
            print(f)
PY
[ -s "$BUILD/gen_targets.txt" ] || die "no generator targets found (is -Dipas=qcom-ife effective?)"

echo "Building $(wc -l < "$BUILD/gen_targets.txt") generator targets"
mapfile -t targets < <(sed "s|^$BUILD/||" "$BUILD/gen_targets.txt")
ninja -C "$BUILD" "${targets[@]}" > "$BUILD/ninja.log" 2>&1 || {
	tail -20 "$BUILD/ninja.log"
	die "ninja failed"
}

echo "Collecting into generated/"
rm -rf "$GEN"
mkdir -p "$GEN/src" "$GEN/include"
for f in control_ids.cpp property_ids.cpp version.cpp qcom-ife_ipa_proxy.cpp; do
	src="$(find "$BUILD" -name "$f" -type f | head -1)"
	[ -n "$src" ] && cp "$src" "$GEN/src/$f" || bad "$f was not generated"
done
if git -C "$TREE" cat-file -e HEAD:generated/src/ipa_pub_key.cpp 2>/dev/null; then
	git -C "$TREE" show HEAD:generated/src/ipa_pub_key.cpp > "$GEN/src/ipa_pub_key.cpp"
	ok "kept the committed ipa_pub_key.cpp"
else
	src="$(find "$BUILD" -name ipa_pub_key.cpp -type f | head -1)"
	[ -n "$src" ] && cp "$src" "$GEN/src/ipa_pub_key.cpp" ||
		bad "ipa_pub_key.cpp was not generated (is openssl installed?)"
fi
# Locate the generated include/libcamera through control_ids.h, which only the
# build has; searching by directory name would find the source tree's one.
anchor="$(find "$BUILD" -type f -path "*/include/libcamera/control_ids.h" | head -1)"
if [ -n "$anchor" ]; then
	cp -r "${anchor%/control_ids.h}" "$GEN/include/libcamera"
else
	bad "include/libcamera/control_ids.h was not generated"
fi
cp "$TREE/gaokun3/config.h" "$GEN/include/config.h"

echo "Checking the result"
for f in control_ids.cpp property_ids.cpp version.cpp ipa_pub_key.cpp qcom-ife_ipa_proxy.cpp; do
	[ -s "$GEN/src/$f" ] || bad "src/$f is missing or empty"
done
for h in control_ids.h property_ids.h formats.h version.h libcamera.h tracepoints.h; do
	find "$GEN/include/libcamera" -name "$h" | grep -q . || bad "include/libcamera/**/$h is missing"
done
find "$GEN/include/libcamera" -name '*_ipa_interface.h' | grep -q . || bad "IPA interface headers are missing"
# Every generated/ path in Android.bp must exist; otherwise the build fails
# much later with "file not found".
while read -r rel; do
	[ -e "$TREE/$rel" ] || bad "Android.bp uses $rel, which was not generated"
done < <(grep -oE '"generated/[A-Za-z0-9_./-]+"' "$TREE/Android.bp" | tr -d '"' | sort -u)

[ "$fail" = 0 ] || die "generated/ is incomplete"
echo "Done: version $(grep -o '"v[^"]*"' "$GEN/src/version.cpp" | head -1). Review the diff and commit generated/."
