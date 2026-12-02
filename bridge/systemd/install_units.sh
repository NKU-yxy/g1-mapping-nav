#!/usr/bin/env bash
# Install the patrol user units on PC2 (run as unitree, with the motors OFF).
#   bash systemd/install_units.sh --bundle ~/wk_maps/my_room   # point ~/wk_maps/active at it
#   bash systemd/install_units.sh --enable                           # also enable at boot
#   bash systemd/install_units.sh --uninstall                        # disable + remove (keeps bundles)
# Copies g1-wk-nav / g1-nav-bridge / g1-patrol / g1-voice to ~/.config/systemd/user and the
# AUTO_NAV drop-in for g1-hiking-v1-direct.service. Never restarts the Hiking unit itself:
# the drop-in takes effect at the next boot or a manual restart with the motors off.
set -euo pipefail
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
dest="$HOME/.config/systemd/user"
units=(g1-wk-nav.service g1-nav-bridge.service g1-patrol.service g1-voice.service)
enable=0 uninstall=0 bundle=""
while (( $# )); do
    case "$1" in
        --enable) enable=1 ;;
        --uninstall) uninstall=1 ;;
        --bundle) bundle="$2"; shift ;;
        *) echo "unknown argument $1"; exit 2 ;;
    esac
    shift
done
if (( uninstall )); then
    systemctl --user disable --now "${units[@]}" 2>/dev/null || true
    for u in "${units[@]}"; do rm -f "$dest/$u"; done
    rm -f "$dest/g1-hiking-v1-direct.service.d/nav.conf"
    systemctl --user daemon-reload
    echo "removed; ~/wk_maps untouched"; exit 0
fi
if [[ -n "$bundle" ]]; then
    bundle="$(cd -- "$bundle" && pwd)"
    python3 "$here/../tools/route_lint.py" "$bundle" --verify   # frozen and unchanged, or stop here
    ln -sfn "$bundle" "$HOME/wk_maps/active"
    echo "active bundle -> $bundle"
fi
[[ -e "$HOME/wk_maps/active" ]] || { echo "no ~/wk_maps/active: pass --bundle <frozen bundle>"; exit 2; }
python3 "$here/../tools/route_lint.py" "$HOME/wk_maps/active" --verify
mkdir -p "$dest/g1-hiking-v1-direct.service.d"
root="$(cd -- "$here/../.." && pwd)"                     # units carry @G1_ROOT@ = this checkout
for u in "${units[@]}"; do sed "s|@G1_ROOT@|$root|g" "$here/$u" > "$dest/$u"; chmod 0644 "$dest/$u"; done
install -m 0644 "$here/g1-hiking-v1-direct.service.d/nav.conf" "$dest/g1-hiking-v1-direct.service.d/nav.conf"
systemctl --user daemon-reload
if (( enable )); then
    systemctl --user enable "${units[@]}"
fi
systemctl --user show g1-hiking-v1-direct.service -p Environment | grep -q G1_NAV_UDP_PORT=47321 \
    && echo "Hiking unit: AUTO_NAV switch on (G1_NAV_UDP_PORT=47321) from the next start" \
    || echo "WARNING: drop-in not visible on g1-hiking-v1-direct.service"
systemctl --user list-unit-files "${units[@]}" --no-pager
echo "start now (motors off): systemctl --user start g1-wk-nav g1-nav-bridge g1-patrol g1-voice"
