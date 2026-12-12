#!/usr/bin/env bash
# Run the JUnit suite on an arm64 Linux coprocessor (e.g. a Pi CM5) over SSH.
#   tools/test_on_cm5.sh [user@host]      default photon@photonvision.local
# Needs Java 25 on the target. Uses WPILib's linuxarm64 desktop natives: the
# linuxsystemcore build links libMrcLib.so, which only exists on a SystemCore.
set -euo pipefail
HOST=${1:-photon@photonvision.local}
VER=2027.0.0-alpha-8
ROOT=$(cd "$(dirname "$0")/.." && pwd)
STAGE=$(mktemp -d); trap 'rm -rf "$STAGE"' EXIT
mkdir -p "$STAGE/lib" "$STAGE/native" "$STAGE/dl"
cd "$ROOT"
cat > "$STAGE/cp.gradle" <<'G'
allprojects { afterEvaluate { p -> p.tasks.register('printTestCp') { doLast {
  println "TESTCP=" + p.sourceSets.test.runtimeClasspath.files.join(':') } } } }
G
CP=$(./gradlew -q --offline -I "$STAGE/cp.gradle" testClasses printTestCp | sed -n 's/^TESTCP=//p')
cp -r build/classes/java/main "$STAGE/main"; cp -r build/classes/java/test "$STAGE/test"
for f in ${CP//:/ }; do [[ $f == *.jar ]] && cp "$f" "$STAGE/lib/"; done
M=https://repo1.maven.org/maven2/org/junit/platform/junit-platform-console-standalone/1.10.1
curl -fsSL -o "$STAGE/lib/junit-console.jar" "$M/junit-platform-console-standalone-1.10.1.jar"
W=https://frcmaven.wpi.edu/artifactory/release/org/wpilib
for a in hal/hal-cpp wpimath/wpimath-cpp ntcore/ntcore-cpp wpinet/wpinet-cpp wpiutil/wpiutil-cpp \
         datalog/datalog-cpp telemetry/telemetry-cpp tunables/tunables-cpp; do
  n=${a#*/}; curl -fsSL -o "$STAGE/dl/$n.zip" "$W/$a/$VER/$n-$VER-linuxarm64.zip"
  unzip -qjo "$STAGE/dl/$n.zip" '*.so' -x '*.debug' -d "$STAGE/native/"
done
rm -rf "$STAGE/dl" "$STAGE/cp.gradle"
rsync -a --delete "$STAGE/" "$HOST:clp-tests/"
ssh "$HOST" 'cd ~/clp-tests && CP=main:test:$(ls lib/*.jar | grep -v junit-console | tr "\n" :) &&
  LD_LIBRARY_PATH=$PWD/native java --enable-native-access=ALL-UNNAMED -Djava.library.path=$PWD/native \
  -jar lib/junit-console.jar execute --class-path "$CP" --scan-class-path --details=summary --disable-banner'
