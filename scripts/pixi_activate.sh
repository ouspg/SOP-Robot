# Strip host /opt/ros/* entries from PATH so CMake and ROS tools stay isolated
# to the Pixi environment rather than finding system /opt/ros libraries.
if [ -n "${PATH:-}" ]; then
    _pixi_rest="${PATH}:"
    _pixi_clean_path=""
    while [ -n "$_pixi_rest" ]; do
        _pixi_dir="${_pixi_rest%%:*}"
        _pixi_rest="${_pixi_rest#*:}"
        case "$_pixi_dir" in
            ""|/opt/ros|/opt/ros/*)
                ;;
            *)
                if [ -n "$_pixi_clean_path" ]; then
                    _pixi_clean_path="${_pixi_clean_path}:${_pixi_dir}"
                else
                    _pixi_clean_path="${_pixi_dir}"
                fi
                ;;
        esac
    done
    export PATH="$_pixi_clean_path"
    unset _pixi_rest _pixi_clean_path _pixi_dir
fi
