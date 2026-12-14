#!/bin/sh
# fail when the backend breaks Clean Architecture: a layer includes
# something it must not know about
cd "$(dirname "$0")/../backend" || exit 1
status=0

for folder in include/vcortex/*/ src/*/; do
    layer=$(basename "$folder")
    case $layer in
        domain) banned='vcortex/(geometry|model|protocol|connectors|io)/|pcl/|nlohmann/|crow|asio' ;;
        geometry) banned='vcortex/(model|protocol|connectors|io)/|pcl/|nlohmann/|crow|asio' ;;
        model) banned='vcortex/(protocol|connectors|io)/|nlohmann/|crow|asio' ;;
        protocol) banned='vcortex/(geometry|model|connectors|io)/|pcl/|crow|asio' ;;
        connectors) banned='vcortex/(geometry|protocol|io)/|pcl/|crow|asio' ;;
        # io may include everything
        io) banned='' ;;
        *)
            echo "$folder: folder $layer is not in the layer table"
            status=1
            continue
            ;;
    esac
    # a ../ path would hide which folder is used
    banned="[^\">]*\.\./${banned:+|$banned}"
    grep -rnE "^[[:space:]]*#[[:space:]]*include[[:space:]]*[<\"]($banned)" "$folder" && status=1
done

[ "$status" -eq 0 ] && echo "layers are clean"
exit "$status"
