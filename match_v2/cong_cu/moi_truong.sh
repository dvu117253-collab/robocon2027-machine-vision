# Enter this folder's own ROS 2 environment: `moi_truong.sh command ...` (does not load ~/.bashrc, does not mix with the ROS installed on the machine).
D=$(cd "$(dirname "$(readlink -f "${BASH_SOURCE[0]}")")/.." && pwd)
giu=()
for v in HOME USER LOGNAME SHELL TERM LANG LC_ALL DISPLAY WAYLAND_DISPLAY XAUTHORITY XDG_RUNTIME_DIR XDG_SESSION_TYPE XDG_CURRENT_DESKTOP \
         DBUS_SESSION_BUS_ADDRESS GALLIUM_DRIVER MESA_D3D12_DEFAULT_ADAPTER_NAME LIBGL_ALWAYS_SOFTWARE \
         __NV_PRIME_RENDER_OFFLOAD __GLX_VENDOR_LIBRARY_NAME __EGL_VENDOR_LIBRARY_FILENAMES http_proxy https_proxy no_proxy PIXI_CACHE_DIR; do
  [ -n "${!v+x}" ] && giu+=("$v=${!v}")
done
exec env -i "${giu[@]}" PATH=/usr/local/bin:/usr/bin:/bin D="$D" bash -c '
  eval "$("$D/.cong_cu/pixi" shell-hook --locked --shell bash --manifest-path "$D/pixi.toml")" || exit 1
  export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_DOMAIN_ID=28 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
  [ -f "$D/install/setup.bash" ] && . "$D/install/setup.bash"
  exec "$@"' moi_truong "$@"
