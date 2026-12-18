#!/bin/sh
# fail when the backend breaks Clean Architecture: a layer includes
# something it must not know about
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
        model) banned='vcortex/io/|nlohmann/|crow|asio' ;;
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

[ "$status" -eq 0 ] && echo "layers are clean"
exit "$status"
