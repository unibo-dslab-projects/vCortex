#!/bin/sh
# fail when the backend breaks Clean Architecture (a layer includes something it must not
# know about) or when the unit tests stop mirroring the source files one to one
cd "$(dirname "$0")/.." || exit 1
status=0

# check <folder> <banned includes> [allowed includes]: allowed wins over banned
check() {
    # a ../ path would hide which folder is used
    banned="[^\">]*\.\./${2:+|$2}"
    found=$(grep -rnE "^[[:space:]]*#[[:space:]]*include[[:space:]]*[<\"]($banned)" "$1")
    [ -n "$3" ] && found=$(printf '%s\n' "$found" | grep -vE "[<\"]($3)")
    [ -z "$found" ] && return
    printf '%s\n' "$found"
    status=1
}

for folder in include/vcortex/*/ src/*/; do
    layer=$(basename "$folder")
    case $layer in
        entities) banned='vcortex/(model|io)/|pcl/|nlohmann/|crow|asio' ;;
        model) banned='vcortex/(app|io)/|nlohmann/|crow|asio' ;;
        # no network, no files, no threads started here
        app) banned='vcortex/io/|pcl/|nlohmann/|crow|asio|thread>|fstream>|filesystem>' ;;
        # io may include everything
        io) banned='' ;;
        *)
            echo "$folder: folder $layer is not in the layer table"
            status=1
            continue
            ;;
    esac
    check "$folder" "$banned"
done

# folders inside a layer with stricter rules than the layer itself
for root in include/vcortex src; do
    check "$root/model/geometry" 'vcortex/(model|io)/|pcl/|nlohmann/|crow|asio' 'vcortex/model/geometry/'
    check "$root/io/formats" 'vcortex/(model/geometry|io)/|pcl/|crow|asio' 'vcortex/io/formats/'
    check "$root/io/files" 'vcortex/io/(web|formats)/|crow|asio'
    check "$root/io/web/messages" 'vcortex/(model|io)/|pcl/|crow|asio' 'vcortex/io/web/messages/'
done

# plain data, nothing to test
data_only='entities/building entities/lidar_point'
# TODO: no unit test yet for these files
untested='io/web/server io/files/offline io/formats/format'

units=$({
    find include/vcortex -name '*.hpp' | sed 's|^include/vcortex/||; s|\.hpp$||'
    find src -name '*.cpp' ! -path src/main.cpp | sed 's|^src/||; s|\.cpp$||'
} | sort -u)
for unit in $units; do
    case " $data_only $untested " in *" $unit "*) continue ;; esac
    [ -f "tests/unit/${unit}_test.cpp" ] && continue
    echo "$unit: no tests/unit/${unit}_test.cpp"
    status=1
done
# a stale list would hide a file that lost its test later
for unit in $untested; do
    [ -f "tests/unit/${unit}_test.cpp" ] || continue
    echo "$unit: has tests/unit/${unit}_test.cpp now; take it off the untested list"
    status=1
done
for test in $(find tests/unit -name '*_test.cpp' | sed 's|^tests/unit/||; s|_test\.cpp$||'); do
    printf '%s\n' "$units" | grep -qx "$test" && continue
    echo "tests/unit/${test}_test.cpp: no source file $test"
    status=1
done

[ "$status" -eq 0 ] && echo "layers and unit tests are clean"
exit "$status"
