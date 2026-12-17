#!/bin/bash
#
# This script adjusts system settings
# To properly run this script relies on being sourced by the "setup-pib.sh"-script
#
# Everything lives in functions on purpose. The previous version declared `local` variables at
# the top level of this sourced file; bash rejects that ("local: can only be used in a
# function"), the variables stayed empty, and the install log showed `cp: cannot create
# regular file ''` while the step still reported success. The call sites now check their
# inputs with require_nonempty (from setup-pib.sh) before any cp/grep/sed runs.

# Raspberry Pi OS ships full KMS (vc4-kms-v3d) and its Wayland session (labwc) needs it.
# Earlier versions of this step rewrote it to the legacy vc4-fkms-v3d on every run; on a
# Raspberry Pi 5 the kernel then reported "No displays found", labwc found 0 GPUs and LightDM
# stopped starting the session. Active vc4-fkms-v3d lines are turned back in place, so their
# config.txt section and overlay options stay, after a backup next to the file. Comments are
# not touched. The new overlay is loaded at the next boot.
function ensure_full_kms_overlay() {
    local config_file="$1"
    local fkms='^[[:space:]]*dtoverlay=vc4-fkms-v3d([,[:space:]]|$)'
    local kms='^[[:space:]]*dtoverlay=vc4-kms-v3d(-pi[0-9]+)?([,[:space:]]|$)'
    local backup

    require_nonempty config_file || return 1

    if grep -Eq "$fkms" "$config_file"; then
        backup="${config_file}.pib-backup-$(date +%Y%m%d%H%M%S)"
        if [ -e "$backup" ]; then
            backup="${backup}-$$"
        fi
        sudo cp "$config_file" "$backup" || return 1
        sudo sed -i -E "s/${fkms}/dtoverlay=vc4-kms-v3d\\1/" "$config_file" || return 1
        print WARN "Restored full KMS (dtoverlay=vc4-kms-v3d) in ${config_file}; previous file: ${backup}. Reboot pib to apply it"
        return 0
    fi

    if ! grep -Eq "$kms" "$config_file"; then
        # An unterminated last line would swallow the appended overlay.
        if [ -s "$config_file" ] && [ -n "$(tail -c 1 "$config_file")" ]; then
            printf '\n' | sudo tee -a "$config_file" > /dev/null || return 1
        fi
        echo "dtoverlay=vc4-kms-v3d" | sudo tee -a "$config_file" > /dev/null || return 1
        print WARN "Added dtoverlay=vc4-kms-v3d to ${config_file}. Reboot pib to apply it"
    fi
}

# PIB_BOOT_CONFIG lets the unit tests run this against a scratch file.
function configure_display_settings() {
    local config_file="${PIB_BOOT_CONFIG:-/boot/firmware/config.txt}"
    local setting

    require_nonempty config_file || return 1

    # Apply display and resolution settings if config file exists
    if [ ! -e "$config_file" ]; then
        print INFO "${config_file} does not exist; display settings were not changed"
        return 0
    fi

    ensure_full_kms_overlay "$config_file" || return 1

    # These firmware directives describe the 1024x600 HDMI panel. Under full KMS the kernel
    # takes the mode from the panel's EDID (disable_fw_kms_setup=1 is the shipped default), so
    # they are kept as they were and nothing here forces a mode or a connector.
    declare -A settingsMap=(
    ["hdmi_force_edid_audio"]="hdmi_force_edid_audio=1"
    ["max_usb_current"]="max_usb_current=1"
    ["hdmi_force_hotplug"]="hdmi_force_hotplug=1"
    ["config_hdmi_boost"]="config_hdmi_boost=7"
    ["hdmi_group"]="hdmi_group=2"
    ["hdmi_mode"]="hdmi_mode=87"
    ["hdmi_drive"]="hdmi_drive=2"
    ["display_rotate"]="display_rotate=0"
    ["hdmi_cvt"]="hdmi_cvt 1024 600 60 6 0 0 0"
    )
    for setting in "${!settingsMap[@]}"
    do
        if grep -q "$setting" "$config_file"; then
            sudo sed -i "/$setting/c\\${settingsMap[$setting]}" "$config_file"
        elif ! grep -q "$setting" "$config_file" && ! grep -q "${settingsMap[$setting]}" "$config_file"; then
            echo "${settingsMap[$setting]}" | sudo tee -a "$config_file" > /dev/null
        fi
    done
    print INFO "Adjusted display resolution and settings"
}

# PIB_BROWSER_DESKTOP_SOURCE and HOME let the unit tests point this at scratch files.
function configure_chromium_password_store() {
    local source_desktop="${PIB_BROWSER_DESKTOP_SOURCE:-/usr/share/applications/x-www-browser.desktop}"
    local browser_desktop="$HOME/.local/share/applications/x-www-browser.desktop"

    require_nonempty HOME source_desktop browser_desktop || return 1

    if [ ! -f "$source_desktop" ]; then
        print INFO "${source_desktop} does not exist; Chromium password store was not changed"
        return 0
    fi

    mkdir -p "$(dirname "$browser_desktop")" || return 1
    cp "$source_desktop" "$browser_desktop" || return 1
    if ! grep -q 'password-store=basic' "$browser_desktop"; then
        sed -i 's|^Exec=x-www-browser %U|Exec=x-www-browser --password-store=basic %U|' "$browser_desktop" || return 1
    fi
    update-desktop-database "$HOME/.local/share/applications" 2>/dev/null || true
    print INFO "Configured Chromium to use basic password store"
}

function configure_gnome_settings() {
    # Activate automatic login settings via regex
    sudo sed -i '/#  AutomaticLogin/{s/#//;s/user1/pib/}' /etc/gdm3/custom.conf
    print INFO "Activated automatic login"

    # Disabling power saving settings
    gsettings set org.gnome.desktop.session idle-delay 0
    gsettings set org.gnome.settings-daemon.plugins.power power-saver-profile-on-low-battery false
    gsettings set org.gnome.settings-daemon.plugins.power ambient-enabled false
    gsettings set org.gnome.settings-daemon.plugins.power idle-dim false
    gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-ac-type 'nothing'
    gsettings set org.gnome.settings-daemon.plugins.power sleep-inactive-battery-type 'nothing'
    print INFO "Disabled power saving settings"

    # Add default ubuntu terminal to favorites
    gsettings set org.gnome.shell favorite-apps "$(gsettings get org.gnome.shell favorite-apps | sed s/.$//), 'org.gnome.Terminal.desktop']"
    print INFO "Added terminal to favorites"
}

# Protect PipeWire (audio capture/playback) from being killed before desktop/test browsers
# when the Pi runs low on memory (PR-2179). Debian's user@.service sets OOMScoreAdjust=100,
# which clamps every unprivileged user unit to >= 100 and leaves pipewire-pulse at +200.
# Lowering user@.service to -200 while keeping DefaultOOMScoreAdjust=200 for general user
# units lets only pipewire/pipewire-pulse/wireplumber claim -200 alongside core containers.
# PIB_SYSTEMD_ROOT lets unit tests point this at a scratch directory.
function configure_pipewire_oom_protection() {
    local systemd_root="${PIB_SYSTEMD_ROOT:-/etc/systemd}"
    local unit

    require_nonempty systemd_root || return 1

    sudo mkdir -p "${systemd_root}/system/user@.service.d" "${systemd_root}/user.conf.d" || return 1
    cat <<'EOF' | sudo tee "${systemd_root}/system/user@.service.d/99-pib-oom.conf" > /dev/null || return 1
# Managed by pib setup (PR-2179): allow protected user audio units to use OOMScoreAdjust=-200.
[Service]
OOMScoreAdjust=-200
EOF

    cat <<'EOF' | sudo tee "${systemd_root}/user.conf.d/99-pib-oom.conf" > /dev/null || return 1
# Managed by pib setup (PR-2179): keep general desktop/test user processes killable first.
[Manager]
DefaultOOMScoreAdjust=200
EOF

    for unit in pipewire.service pipewire-pulse.service wireplumber.service; do
        sudo mkdir -p "${systemd_root}/user/${unit}.d" || return 1
        cat <<'EOF' | sudo tee "${systemd_root}/user/${unit}.d/99-pib-oom.conf" > /dev/null || return 1
# Managed by pib setup (PR-2179): protect robot audio from the kernel OOM killer.
[Service]
OOMScoreAdjust=-200
EOF
    done

    sudo systemctl daemon-reload 2>/dev/null || true
    systemctl --user daemon-reload 2>/dev/null || true
    print INFO "Configured OOM protection for PipeWire user audio services"
}

# ---- host network resilience (PR-2448) ---------------------------------------------------
#
# A pib in the field loses its Wi-Fi connection during long downloads, apt and git then
# stall or fail, and the setup log only shows a timeout. These three drop-ins are written
# before the first download (setup-pib.sh calls configure_host_network_resilience early as
# its own step) and again from set_system_settings(), and every one of them is idempotent.
# PIB_NM_CONF_DIR, PIB_GAI_CONF, PIB_APT_CONF_DIR and PIB_HAS_IPV6_DEFAULT_ROUTE let the
# unit tests write into a scratch directory instead of /etc.

# write_managed_file TARGET CONTENT: install CONTENT (printf '%s\n') at TARGET only when it
# differs. Re-running setup must not touch the file, so a drop-in that is already correct
# keeps its inode and its mtime.
function write_managed_file() {
    local target="$1"
    local content="$2"
    local existing=""

    require_nonempty target || return 1

    if [ -f "$target" ]; then
        existing="$(cat "$target")"
        if [ "$existing" = "$content" ]; then
            return 0
        fi
    fi

    sudo mkdir -p "$(dirname "$target")" || return 1
    printf '%s\n' "$content" | sudo tee "$target" > /dev/null || return 1
}

# NetworkManager turns Wi-Fi power save on by default. On a Pi that shows up as latency
# spikes and as "DISASSOC_LOW_ACK" disconnects while the update pulls images or models.
# 2 = disabled (NetworkManager's own enum).
function configure_wifi_power_save() {
    local nm_conf_dir="${PIB_NM_CONF_DIR:-/etc/NetworkManager/conf.d}"
    local conf_file="${nm_conf_dir}/99-pib-wifi-powersave.conf"

    require_nonempty nm_conf_dir conf_file || return 1

    write_managed_file "$conf_file" '# Managed by pib setup (PR-2448): prevent Wi-Fi power-save latency spikes and DISASSOC_LOW_ACK.
[connection]
wifi.powersave = 2' || return 1

    # Both are best effort: without NetworkManager (or without a wlan0) the drop-in above
    # still applies at the next boot, and neither failure may fail the step.
    sudo nmcli general reload > /dev/null 2>&1 || true
    if command_exists iw; then
        sudo iw dev wlan0 set power_save off > /dev/null 2>&1 || true
    fi
    print INFO "Configured Wi-Fi power save off in ${conf_file}"
}

# /etc/gai.conf orders the resolver's address families. Debian's stock file only carries the
# commented example; on a network without working IPv6 every getaddrinfo then tries the
# AAAA answer first and waits for the timeout. The line is appended once and existing
# entries are kept as they are.
function configure_ipv4_precedence() {
    local gai_conf="${PIB_GAI_CONF:-/etc/gai.conf}"
    local precedence_line="precedence ::ffff:0:0/96 100"

    require_nonempty gai_conf precedence_line || return 1

    if [ -f "$gai_conf" ] && grep -qE '^[[:space:]]*precedence[[:space:]]+::ffff:0:0/96([[:space:]]|$)' "$gai_conf"; then
        print INFO "IPv4 precedence already configured in ${gai_conf}"
        return 0
    fi

    sudo mkdir -p "$(dirname "$gai_conf")" || return 1
    # An unterminated last line would swallow the appended entry.
    if [ -s "$gai_conf" ] && [ -n "$(tail -c 1 "$gai_conf")" ]; then
        printf '\n' | sudo tee -a "$gai_conf" > /dev/null || return 1
    fi
    printf '%s\n' "$precedence_line" | sudo tee -a "$gai_conf" > /dev/null || return 1
    print INFO "Configured IPv4 precedence in ${gai_conf}"
}

# apt's default is to give up on the first stalled connection: no retries, and with a
# broken IPv6 route every mirror is tried over IPv6 first. ForceIPv4 is only written when
# the host has no default IPv6 route, so an IPv6-only network keeps working. A test sets
# PIB_HAS_IPV6_DEFAULT_ROUTE to "1" or "0" to pin the answer.
function configure_apt_network_hardening() {
    local apt_conf_dir="${PIB_APT_CONF_DIR:-/etc/apt/apt.conf.d}"
    local conf_file="${apt_conf_dir}/99-pib-network"
    local has_ipv6="${PIB_HAS_IPV6_DEFAULT_ROUTE:-}"
    local content

    require_nonempty apt_conf_dir || return 1

    if [ -z "$has_ipv6" ]; then
        has_ipv6="0"
        if command_exists ip && ip -6 route show default 2>/dev/null | grep -q .; then
            has_ipv6="1"
        fi
    fi

    content='// Managed by pib setup (PR-2448): tolerate transient DNS/HTTP stalls.
Acquire::Retries "5";
Acquire::http::Timeout "30";
Acquire::https::Timeout "30";'
    if [ "$has_ipv6" != "1" ]; then
        content="// Managed by pib setup (PR-2448): tolerate transient DNS/HTTP stalls.
Acquire::ForceIPv4 \"true\";
Acquire::Retries \"5\";
Acquire::http::Timeout \"30\";
Acquire::https::Timeout \"30\";"
    fi

    write_managed_file "$conf_file" "$content" || return 1
    print INFO "Configured APT network hardening in ${conf_file} (IPv6 default route: ${has_ipv6})"
}

# One step for the three drop-ins, so setup-pib.sh can run it early and
# set_system_settings() can keep the settings repaired on an installed robot.
function configure_host_network_resilience() {
    local status=0

    configure_wifi_power_save || status=1
    configure_ipv4_precedence || status=1
    configure_apt_network_hardening || status=1
    return "$status"
}

function set_system_settings() {
    local status=0

    print INFO "Adjusting system settings"

    sudo systemctl daemon-reload
    sudo systemctl enable ssh --now

    configure_host_network_resilience || status=1
    configure_pipewire_oom_protection || status=1

    if is_supported_raspbian; then
        configure_display_settings || status=1
    fi

    if is_supported_raspbian && [ "$DIST_VERSION" = "trixie" ]; then
        configure_chromium_password_store || status=1
    fi

    if is_ubuntu_noble; then
        configure_gnome_settings || status=1
    fi

    if [ "$status" -eq 0 ]; then
        print SUCCESS "System settings adjusted"
    else
        print ERROR "System settings were not fully adjusted"
    fi
    return "$status"
}

# PIB_SYSTEM_SETTINGS_DEFINE_ONLY=1 lets the unit tests source the functions without running them.
if [ "${PIB_SYSTEM_SETTINGS_DEFINE_ONLY:-0}" != "1" ]; then
    set_system_settings
fi
