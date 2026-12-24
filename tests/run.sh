#!/bin/sh
set -eu
cd "$(dirname "$0")"
dir=$(mktemp -d)
trap 'rm -rf "$dir"' EXIT
for count in 5 8; do
  "${CXX:-c++}" -std=c++11 -Wall -Wextra -Werror -pedantic -DSENSOR_COUNT="$count" controller.cpp -o "$dir/controller"
  "$dir/controller"
done
"${CXX:-c++}" -std=c++11 -Wall -Wextra -Werror -pedantic replay.cpp -o "$dir/replay"
node dashboard.cjs "$dir/replay"
