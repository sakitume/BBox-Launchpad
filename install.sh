#!/bin/bash
#
# BBox Launchpad installer.
#
# Usage (fresh install, run on the Klipper host over SSH):
#   wget -O - https://raw.githubusercontent.com/sakitume/BBox-Launchpad/main/install.sh | bash
#
# This clones the repo to ~/BBox-Launchpad, links the Klipper
# extras and config files into place, seeds a ~/printer_data/config/bt_config
# folder with example config (without ever overwriting a file you already
# have there), installs the UI, and optionally wires up the Nginx /bbox/
# location block, a moonraker.conf [update_manager] entry, and the required
# printer.cfg includes (each shown to you and confirmed before any edit,
# with a backup taken first).
#
# Safe to re-run: re-running from an existing clone detects the install and
# offers a small Update/Uninstall menu instead of installing again. Update
# pulls new commits (if any) and re-links/re-patches; Uninstall reverses
# everything this script added, with the same confirm+backup pattern as
# install, and asks whether to keep bt_config/ (it may hold your
# customizations).
#
# The paths below can be overridden via environment variables, e.g. for
# testing against a scratch directory instead of the real config.

set -eu
export LC_ALL=C

# --- Color support ---------------------------------------------------------
# Off by default whenever stdout isn't a real terminal - piped through
# `wget | bash`, redirected to a log file, or run unattended by Moonraker's
# install_script - or when NO_COLOR is set (https://no-color.org/), so
# escape codes never leak into logs or non-interactive output.
if [ -t 1 ] && [ -z "${NO_COLOR:-}" ] && command -v tput > /dev/null 2>&1 \
   && [ "$(tput colors 2>/dev/null || echo 0)" -ge 8 ]; then
    C_RESET="$(tput sgr0)"
    C_BOLD="$(tput bold)"
    C_CYAN="$(tput setaf 6)"
    C_YELLOW="$(tput setaf 3)"
    C_GREEN="$(tput setaf 2)"
    C_RED="$(tput setaf 1)"
else
    C_RESET="" C_BOLD="" C_CYAN="" C_YELLOW="" C_GREEN="" C_RED=""
fi

function stage_header {
    # $1 = stage title. Marks the start of a new phase of the install/update/
    # uninstall so scrolled-past terminal output is easier to scan.
    echo ""
    echo "${C_CYAN}${C_BOLD}=== $1 ===${C_RESET}"
}

KLIPPER_PATH="${KLIPPER_PATH:-${HOME}/klipper}"
CONFIG_PATH="${CONFIG_PATH:-${HOME}/printer_data/config}"
INSTALL_PATH="${INSTALL_PATH:-${HOME}/BBox-Launchpad}"
REPO_URL="${REPO_URL:-https://github.com/sakitume/BBox-Launchpad.git}"

EXTRAS_PATH="${KLIPPER_PATH}/klippy/extras"
BT_SOFTWARE_DIR="${CONFIG_PATH}/bbox_toolchanger"
BT_USER_CONFIG_DIR="${CONFIG_PATH}/bt_config"
UI_DEST="${CONFIG_PATH}/bbox-ui"
NGINX_SITES_DIR="${NGINX_SITES_DIR:-/etc/nginx/sites-enabled}"
# The site file used when no web-client site is found at all (nginx_client_sites falls
# back to it, so the "not found, here are the instructions" path still works).
NGINX_CONF="${NGINX_SITES_DIR}/mainsail"
# Deliberately NOT sites-enabled/ itself: Debian's nginx.conf includes
# sites-enabled/* with a bare glob (no extension filter), so a .bak file left
# in place there gets loaded as its own server block too - duplicating
# `listen 80 default_server` and breaking `nginx -t` until it's removed.
NGINX_BACKUP_DIR="/etc/nginx"
MOONRAKER_CONF="${CONFIG_PATH}/moonraker.conf"

PRINTER_CFG_BEGIN="#--[ Begin: BBox Launchpad config files ]"
PRINTER_CFG_END="#--[ End: BBox Launchpad config files ]"
# Matches Klipper's autosave marker line without pinning to its exact
# dash/spacing formatting - just the leading "#*#" sigil (unique to
# Klipper's auto-generated block) with SAVE_CONFIG somewhere after it.
SAVE_CONFIG_MARKER_PATTERN='^#\*#.*SAVE_CONFIG'
NGINX_BLOCK_BEGIN="# BEGIN bbox_toolchanger"
NGINX_BLOCK_END="# END bbox_toolchanger"

# Mainsail integration. The sidebar entry lives in Mainsail's custom-theme dir
# and is served to the browser by Moonraker's file server; the embedded view is
# a Mainsail "webcam" using its `iframe` service, which is the only supported
# way to render a custom page inside Mainsail's own chrome (navi.json entries
# render as a plain <a href> and cannot embed).
MAINSAIL_THEME_DIR="${CONFIG_PATH}/.theme"
NAVI_JSON="${MAINSAIL_THEME_DIR}/navi.json"
NAVI_TITLE="BBox Launchpad"
WEBCAM_SECTION="[webcam BBox Launchpad]"

# --- Small shared helper -----------------------------------------------

function ask_yes_no {
    # $1 = prompt text (include your own "[y/N] "/"[Y/n] " suffix)
    # $2 = default reply ("y" or "n") used ONLY when a real tty is present
    #      and the user just hits Enter. When no tty is available at all
    #      (e.g. a non-interactive Moonraker-triggered update running
    #      install_script unattended), we always answer "no" - safe/no-op -
    #      regardless of the requested default, since nobody was actually
    #      there to agree to a file edit.
    local prompt="$1" default="${2:-n}" reply=""
    echo -n "$prompt"
    if ! read -r reply < /dev/tty 2>/dev/null; then
        echo "(no tty available, assuming no)"
        return 1
    fi
    [ -z "$reply" ] && reply="$default"
    case "$reply" in
        [Yy]*) return 0 ;;
        *) return 1 ;;
    esac
}

function insert_before_marker_or_append {
    # Reads a block from stdin and writes it into $1: just above the first
    # line matching the extended-regex pattern $2 if found, otherwise
    # appended at the end of the file. Used to keep our printer.cfg block
    # above Klipper's auto-generated SAVE_CONFIG region, which Klipper
    # truncates and regenerates from that marker onward on every
    # SAVE_CONFIG - anything appended below it would be silently lost on
    # the next save.
    local file="$1" marker="$2" tmpfile line_num
    local block
    block="$(cat)"
    if grep -qE "$marker" "$file" 2>/dev/null; then
        line_num="$(grep -nE "$marker" "$file" | head -n 1 | cut -d: -f1)"
        tmpfile="$(mktemp)"
        head -n "$((line_num - 1))" "$file" > "$tmpfile"
        {
            echo ""
            echo "$block"
            echo ""
        } >> "$tmpfile"
        tail -n "+${line_num}" "$file" >> "$tmpfile"
        cp "$tmpfile" "$file"
        rm -f "$tmpfile"
    else
        {
            echo ""
            echo "$block"
        } >> "$file"
    fi
}

function strip_marked_block {
    # Prints $1 with all lines between (and including) the $2/$3 markers
    # removed. If a $2 (begin) marker is never followed by its $3 (end) marker, or a
    # second begin comes before the first one ended, everything after that begin line
    # would be taken for the block (to the end of the file, or into the next block): so
    # nothing is removed, the file is printed unchanged and the status is 2. Callers that
    # change a file must check the status before using the output.
    local file="$1" begin="$2" end="$3"
    awk -v begin="$begin" -v end="$end" '
        { line[NR] = $0 }
        END {
            skip = 0; bad = 0
            for (i = 1; i <= NR; i++) {
                if (index(line[i], begin)) { if (skip) bad = 1; skip = 1 }
                if (skip == 0) out[++n] = line[i]
                if (index(line[i], end)) skip = 0
            }
            if (skip || bad) {
                for (i = 1; i <= NR; i++) print line[i]
                exit 2
            }
            for (i = 1; i <= n; i++) print out[i]
        }
    ' "$file"
}

function block_is_intact {
    # True when every begin marker ($2) in file $1 has its end marker ($3) after it.
    strip_marked_block "$1" "$2" "$3" > /dev/null
}

function explain_unterminated_block {
    # $1 = message tag, $2 = file, $3 = the end marker line the block should have.
    echo "${C_YELLOW}[WARNING]${C_RESET} $1 The BBox Launchpad block in $2 has a begin marker without its end marker, so"
    echo "${C_YELLOW}[WARNING]${C_RESET} $1 everything after the begin line would be taken for the block. Nothing was changed."
    echo "$1 Put this line back after the block's last line (or remove the block by hand), then run this again:"
    echo "$1   $3"
}

# Every external command this script relies on (shell builtins aside). Checked up front so
# a missing one stops the run here with a clear message, instead of failing halfway
# through a patch. It matters most for the ones whose failures are deliberately ignored
# further down: a missing curl would silently skip the Moonraker restart, for example.
# All of these are standard on Raspberry Pi OS / Debian; this is for stripped-down hosts.
function check_prerequisites {
    local missing="" pkgs="" cmd pkg
    for cmd in git curl awk sed grep find cut head tail tr date cp ln mkdir rm cat \
               mktemp readlink realpath sort timeout systemctl; do
        if command -v "$cmd" > /dev/null 2>&1; then
            continue
        fi
        missing="$missing $cmd"
        case "$cmd" in
            git)       pkg=git ;;
            curl)      pkg=curl ;;
            awk)       pkg=gawk ;;
            sed)       pkg=sed ;;
            grep)      pkg=grep ;;
            find)      pkg=findutils ;;
            systemctl) pkg=systemd ;;
            *)         pkg=coreutils ;;
        esac
        case " $pkgs " in
            *" $pkg "*) ;;
            *) pkgs="$pkgs $pkg" ;;
        esac
    done

    if [ -n "$missing" ]; then
        echo "${C_RED}[ERROR]${C_RESET} These required commands were not found:${missing}"
        echo "${C_RED}[ERROR]${C_RESET} On Debian/Raspberry Pi OS, install them with:  sudo apt install${pkgs}"
        echo "${C_RED}[ERROR]${C_RESET} Then re-run this script."
        exit 1
    fi

    # Optional: only some steps need these, and those steps cope without them.
    if ! command -v python3 > /dev/null 2>&1; then
        echo "${C_YELLOW}[PRE-CHECK]${C_RESET} python3 not found: the Mainsail sidebar entry can't be added automatically."
    fi
    if ! command -v sudo > /dev/null 2>&1; then
        echo "${C_YELLOW}[PRE-CHECK]${C_RESET} sudo not found: the Nginx /bbox/ block can't be added automatically."
    fi
}

function preflight_checks {
    echo "[PRE-CHECK] Checking environment..."

    if [ "$(id -u)" -eq 0 ]; then
        echo "${C_RED}[ERROR]${C_RESET} Do not run this script as root."
        exit 1
    fi

    check_prerequisites

    if ! systemctl list-units --full -all -t service --no-legend 2>/dev/null | grep -qF 'klipper.service'; then
        echo "${C_RED}[ERROR]${C_RESET} klipper.service not found. Install Klipper first."
        exit 1
    fi

    if [ ! -d "$EXTRAS_PATH" ]; then
        echo "${C_RED}[ERROR]${C_RESET} Klipper extras directory not found at $EXTRAS_PATH"
        exit 1
    fi

    if [ ! -d "$CONFIG_PATH" ]; then
        echo "${C_RED}[ERROR]${C_RESET} $CONFIG_PATH not found. Expected a standard printer_data layout."
        exit 1
    fi

    # A non-symlink file in sites-enabled/ is still loaded by Debian's bare
    # `include sites-enabled/*` glob, so a stray .bak becomes a live server
    # block. It also makes KIAUH's port picker believe that port is taken
    # (it scans every file there for `listen` directives), which is how a
    # leftover backup can silently push Mainsail onto an unexpected port.
    local stray
    stray="$(find /etc/nginx/sites-enabled -maxdepth 1 -type f 2>/dev/null || true)"
    if [ -n "$stray" ]; then
        echo "${C_YELLOW}[PRE-CHECK]${C_RESET} Stray non-symlink file(s) in /etc/nginx/sites-enabled/:"
        echo "$stray" | sed 's/^/[PRE-CHECK]   /'
        echo "${C_YELLOW}[PRE-CHECK]${C_RESET} nginx loads these as live server blocks and KIAUH counts their"
        echo "${C_YELLOW}[PRE-CHECK]${C_RESET} listen ports as in-use. Move them out of sites-enabled/ if unintended."
    fi

    echo "[PRE-CHECK] OK"
}

function check_download {
    if [ -d "$INSTALL_PATH" ]; then
        if [ ! -d "$INSTALL_PATH/.git" ]; then
            echo "${C_RED}[ERROR]${C_RESET} $INSTALL_PATH already exists but is not a git repository."
            echo "${C_RED}[ERROR]${C_RESET} Move it aside or remove it, then re-run this script."
            exit 1
        fi
        echo "[DOWNLOAD] $INSTALL_PATH already exists, skipping clone."
    else
        echo "[DOWNLOAD] Cloning $REPO_URL to $INSTALL_PATH..."
        git clone "$REPO_URL" "$INSTALL_PATH"
    fi
}

function show_version_info {
    local local_sha remote_sha
    local_sha="$(git -C "$INSTALL_PATH" rev-parse --short HEAD 2>/dev/null || echo unknown)"
    echo "[VERSION] Installed: $local_sha"
    # GIT_TERMINAL_PROMPT=0 makes git fail fast instead of blocking on a
    # credential prompt (e.g. HTTPS against a private repo with no cached
    # credentials) - this is just an informational version check, not worth
    # ever hanging the installer over. timeout is a second layer of defense
    # in case something still tries to reach out over the network.
    remote_sha="$(GIT_TERMINAL_PROMPT=0 timeout 5 git ls-remote "$REPO_URL" main 2>/dev/null | awk '{print $1}' | cut -c1-7)" || true
    if [ -n "$remote_sha" ] && [ "$remote_sha" != "$local_sha" ]; then
        echo "[VERSION] Update available: $remote_sha (choose Update below, or: cd $INSTALL_PATH && git pull)"
    fi
}

function detect_install_state {
    INSTALLED=false

    local f target
    for f in "$INSTALL_PATH"/bbox_toolchanger/*.py; do
        [ -e "$f" ] || continue
        target="$EXTRAS_PATH/$(basename "$f")"
        if [ -L "$target" ]; then
            INSTALLED=true
            return
        fi
    done

    if [ -d "$BT_SOFTWARE_DIR" ]; then
        for f in "$BT_SOFTWARE_DIR"/*.cfg; do
            [ -e "$f" ] || continue
            if [ -L "$f" ]; then
                INSTALLED=true
                return
            fi
        done
    fi

    local printer_cfg="$CONFIG_PATH/printer.cfg"
    if [ -f "$printer_cfg" ]; then
        if grep -qF "$PRINTER_CFG_BEGIN" "$printer_cfg" 2>/dev/null; then
            INSTALLED=true
            return
        fi
        if grep -qE '^\s*\[include\s+bbox_toolchanger/bt_base\.cfg\]' "$printer_cfg" 2>/dev/null \
           && grep -qE '^\s*\[include\s+bbox_toolchanger/bt_utils\.cfg\]' "$printer_cfg" 2>/dev/null \
           && grep -qE '^\s*\[include\s+bt_config/bt_customize\.cfg\]' "$printer_cfg" 2>/dev/null \
           && grep -qE '^\[bbox_toolchanger\]' "$printer_cfg" 2>/dev/null; then
            INSTALLED=true
            return
        fi
    fi
}

# Removes symlinks in $1 that match glob $2, that point into this clone's bbox_toolchanger/
# folder, and whose target no longer exists. When a release renames or drops a file, the
# link we made for it would otherwise stay behind: a dangling .py in Klipper's extras folder
# or a dangling .cfg beside the config. Only links we made are touched (the target must live
# under $INSTALL_PATH/bbox_toolchanger/), so a user's own file there is never removed.
function remove_stale_links {
    local dir="$1" pattern="$2" link target
    [ -d "$dir" ] || return 0
    for link in "$dir"/$pattern; do
        [ -L "$link" ] || continue
        [ -e "$link" ] && continue
        target="$(readlink "$link")"
        case "$target" in
            "$INSTALL_PATH"/bbox_toolchanger/*)
                rm -f "$link"
                echo "[INSTALL] Removed stale link $link (the file it pointed to no longer exists)"
                ;;
        esac
    done
    return 0
}

function link_extras {
    echo "[INSTALL] Linking Klipper extras..."
    for f in "$INSTALL_PATH"/bbox_toolchanger/*.py; do
        [ -e "$f" ] || continue
        ln -sfn "$f" "$EXTRAS_PATH/$(basename "$f")"
    done
    remove_stale_links "$EXTRAS_PATH" 'bbox*.py'
    # Force Klipper to re-import fresh source instead of trusting a stale .pyc.
    rm -f "$EXTRAS_PATH"/__pycache__/bbox*.pyc
    echo "[INSTALL] Linked:"
    ls -l "$EXTRAS_PATH" | grep bbox || true
}

function link_config_cfgs {
    echo "[INSTALL] Linking BBox Launchpad config files into $BT_SOFTWARE_DIR..."
    mkdir -p "$BT_SOFTWARE_DIR"
    for f in "$INSTALL_PATH"/bbox_toolchanger/*.cfg; do
        [ -e "$f" ] || continue
        ln -sfn "$f" "$BT_SOFTWARE_DIR/$(basename "$f")"
    done
    remove_stale_links "$BT_SOFTWARE_DIR" '*.cfg'
}

function install_examples {
    BT_CUSTOMIZE_JUST_CREATED=false
    local examples_dir="$INSTALL_PATH/examples"
    if [ ! -d "$examples_dir" ]; then
        return
    fi
    echo "[INSTALL] Setting up $BT_USER_CONFIG_DIR..."
    mkdir -p "$BT_USER_CONFIG_DIR"
    for src in "$examples_dir"/*; do
        [ -e "$src" ] || continue
        local name dest
        name="$(basename "$src")"
        dest="$BT_USER_CONFIG_DIR/$name"
        if [ -e "$dest" ]; then
            echo "[INSTALL] $dest already exists, leaving it alone."
        else
            cp "$src" "$dest"
            echo "[INSTALL] Created $dest (the Setup pages fill it in)."
            if [ "$name" = "bt_customize.cfg" ]; then
                BT_CUSTOMIZE_JUST_CREATED=true
            fi
        fi
    done
    # Not seeded: bt_customize_examples.cfg lives in bbox_toolchanger/ (linked by link_config_cfgs),
    # so every install and Update refreshes it.
    echo "[INSTALL] Hand-edit examples: $BT_SOFTWARE_DIR/bt_customize_examples.cfg (refreshed on every update; never include it)"
}

function remind_bt_customize_if_needed {
    # Only nag the first time bt_customize.cfg is created fresh from the
    # template - if it already existed (whether or not the user has gotten
    # around to editing it yet), install_examples left it alone and we have
    # nothing new to tell them.
    if [ "${BT_CUSTOMIZE_JUST_CREATED:-false}" = true ]; then
        echo ""
        echo "${C_YELLOW}${C_BOLD}=================================================${C_RESET}"
        echo "${C_YELLOW}${C_BOLD}[NEXT STEP] $BT_USER_CONFIG_DIR/bt_customize.cfg was just created from the${C_RESET}"
        echo "${C_YELLOW}${C_BOLD}[NEXT STEP] short default template. Open the BBox Launchpad control panel (add /bbox/ to the address${C_RESET}"
        echo "${C_YELLOW}${C_BOLD}[NEXT STEP] you use for Mainsail), go to Setup and review the Checklist. Use the user interface${C_RESET}"
        echo "${C_YELLOW}${C_BOLD}[NEXT STEP] to configure your toolchanger (type, hotend tool heaters/sensors, docking bays, etc)${C_RESET}"
        echo "${C_YELLOW}${C_BOLD}=================================================${C_RESET}"
    fi
}

function install_ui {
    local ui_src="$INSTALL_PATH/bbox-ui-dist"
    if [ ! -d "$ui_src" ]; then
        echo "[INSTALL] No bbox-ui-dist found, skipping UI install."
        return
    fi
    echo "[INSTALL] Linking the UI: $UI_DEST -> $ui_src"
    # A link, not a copy: Mainsail's and Fluidd's Update only pull the clone and never run this
    # script. An older install's copied folder is removed first, because `ln` onto an existing
    # folder puts the link inside it.
    if [ ! -L "$UI_DEST" ]; then
        rm -rf "$UI_DEST"
    fi
    ln -sfn "$ui_src" "$UI_DEST"
}

function remove_ui {
    # -L as well as -d: a link whose target is gone fails -d. No trailing slash on UI_DEST, so
    # a link is removed and the clone it points at is left alone.
    if [ -L "$UI_DEST" ] || [ -d "$UI_DEST" ]; then
        rm -rf "$UI_DEST"
        echo "[UNINSTALL] Removed $UI_DEST"
    fi
}

function nginx_block {
    cat <<EOF
    ${NGINX_BLOCK_BEGIN}
    location = /bbox {
        return 301 /bbox/;
    }
    # index.html names the current hashed bundle, so the browser must revalidate it on
    # every load or it can keep running an old UI after an update. Served for /bbox/, for
    # /bbox/index.html and for the try_files fallback below; the hashed files in assets/
    # are unaffected and stay cacheable.
    location = /bbox/index.html {
        alias ${UI_DEST}/index.html;
        add_header Cache-Control "no-cache";
    }
    location /bbox/ {
        alias ${UI_DEST}/;
        index index.html;
        try_files \$uri \$uri/ /bbox/index.html;
    }
    ${NGINX_BLOCK_END}
EOF
}

# --- Web-client sites (Mainsail, Fluidd, ...) ------------------------------
# A printer can have Mainsail, Fluidd or both, each with its own nginx site file and port.
# Every one needs the /bbox/ block: Fluidd resolves the embedded view's relative URL against
# its own port, and without the block that port answers with Fluidd itself.

function nginx_client_sites {
    # Prints one site file per line: every regular file (or link to one) in sites-enabled
    # that proxies Moonraker (KIAUH's `apiserver` upstream). Stray backups are
    # skipped (the pre-check already
    # warns about them, and patching one would be wrong). With nothing found it prints
    # $NGINX_CONF so the caller reports "not found".
    local f name found=0
    for f in "$NGINX_SITES_DIR"/*; do
        [ -f "$f" ] || continue
        name="$(basename "$f")"
        case "$name" in
            *.bak*|*~|*.orig|*.dpkg-*|*.save|*.swp) continue ;;
        esac
        grep -q "apiserver" "$f" 2>/dev/null || continue
        echo "$f"
        found=1
    done
    if [ "$found" = 0 ]; then
        echo "$NGINX_CONF"
    fi
}

function nginx_site_kind {
    # Prints mainsail, fluidd or other, from the site's file name and its `root` line.
    # Every `root` line is read, and both names present counts as mainsail (also for one file
    # holding two servers): the doubtful cases keep the Mainsail offers.
    local f="$1" hay
    hay="$(basename "$f") $(basename "$(readlink -f "$f" 2>/dev/null || echo "$f")") $(sed -n 's/^[[:space:]]*root[[:space:]]\+\([^;]*\);.*/\1/p' "$f" 2>/dev/null | tr '\n' ' ')"
    hay="$(printf '%s' "$hay" | tr '[:upper:]' '[:lower:]')"
    case "$hay" in
        *mainsail*) echo mainsail ;;
        *fluidd*) echo fluidd ;;
        *) echo other ;;
    esac
}

function nginx_site_port {
    # The first live `listen` port of a site file (80 if none can be read). Any address form
    # may precede it: 81, 0.0.0.0:81, *:81, localhost:81, [::]:81. A bare address with no port
    # (listen 127.0.0.1;) and unix sockets do not match, so they fall back to 80.
    local port
    port="$(sed -n 's/^[[:space:]]*listen[[:space:]]\+\([^[:space:];]*:\)\{0,1\}\([0-9]\+\)[[:space:];].*/\2/p' "$1" 2>/dev/null | head -n 1)"
    echo "${port:-80}"
}

function nginx_kind_label {
    case "$1" in
        mainsail) echo "Mainsail" ;;
        fluidd) echo "Fluidd" ;;
        *) echo "that web client" ;;
    esac
}

function mainsail_integration_wanted {
    # False only when web-client sites were found and every one is Fluidd. Nothing found,
    # or anything that is not clearly Fluidd, keeps the Mainsail offers.
    local f any=0 nonfluidd=0
    while IFS= read -r f; do
        [ -f "$f" ] || continue
        any=1
        [ "$(nginx_site_kind "$f")" = "fluidd" ] || nonfluidd=1
    done <<< "$(nginx_client_sites)"
    [ "$any" = 0 ] || [ "$nonfluidd" = 1 ]
}

function nginx_has_fluidd_site {
    local f
    while IFS= read -r f; do
        [ -f "$f" ] || continue
        [ "$(nginx_site_kind "$f")" = "fluidd" ] && return 0
    done <<< "$(nginx_client_sites)"
    return 1
}

function print_nginx_instructions {
    echo "[NGINX] Add the following inside the 'server { }' block of your web client's"
    echo "[NGINX] (Mainsail or Fluidd) Nginx site config (commonly $NGINX_CONF), then run:"
    echo "[NGINX]   sudo nginx -t && sudo systemctl reload nginx"
    echo ""
    nginx_block
    echo ""
}

# The marker that tells us a /bbox/ block already has the index.html no-cache rule.
NGINX_NOCACHE_MARK="location = /bbox/index.html"

function install_nginx_conf_checked {
    # $1 = new config (temp file), $2 = backup to restore on any failure. Writes it, then
    # nginx -t, then reload; any failure puts the backup back. Returns 0 only if all passed.
    local newconf="$1" backup="$2"
    if ! sudo cp "$newconf" "$NGINX_CONF"; then
        echo "${C_RED}[ERROR]${C_RESET} Could not write $NGINX_CONF (sudo failed)."
        return 1
    fi
    if ! sudo nginx -t; then
        echo "${C_RED}[ERROR]${C_RESET} nginx -t failed, restoring backup."
        sudo cp "$backup" "$NGINX_CONF" || cp "$backup" "$NGINX_CONF"
        return 1
    fi
    if ! sudo systemctl reload nginx; then
        echo "${C_RED}[ERROR]${C_RESET} Could not reload nginx (sudo failed). Restoring backup."
        sudo cp "$backup" "$NGINX_CONF" || cp "$backup" "$NGINX_CONF"
        return 1
    fi
    echo "[NGINX] Reloaded."
}

function offer_nginx_block_upgrade {
    # Our marked block exists but predates the index.html no-cache rule. Offer to swap it
    # for the current block (confirm + backup, like every other edit here).
    if ! block_is_intact "$NGINX_CONF" "$NGINX_BLOCK_BEGIN" "$NGINX_BLOCK_END"; then
        explain_unterminated_block "[NGINX]" "$NGINX_CONF" "$NGINX_BLOCK_END"
        return
    fi
    echo "[NGINX] The BBox Launchpad block in $NGINX_CONF has no no-cache rule for index.html, so a"
    echo "[NGINX] browser can keep running an old UI after an update until it is hard-reloaded."
    echo "[NGINX] The block would be replaced with:"
    nginx_block

    local last_line
    last_line="$(tail -n 1 "$NGINX_CONF" | tr -d '[:space:]')"
    if [ "$last_line" != "}" ]; then
        echo "[NGINX] Could not confidently locate the end of the server block (last line isn't a lone '}')."
        echo "[NGINX] Skipping automatic edit. Replace the block between the BEGIN/END bbox_toolchanger"
        echo "[NGINX] markers by hand, then: sudo nginx -t && sudo systemctl reload nginx"
        return
    fi

    if ! ask_yes_no "[NGINX] Replace it now (backs up the file first)? [y/N] " "n"; then
        echo "[NGINX] Skipped."
        return
    fi

    local backup tmpfile stripped
    backup="$NGINX_BACKUP_DIR/$(basename "$NGINX_CONF").bak-$(date +%Y%m%d-%H%M%S)"
    if ! sudo cp "$NGINX_CONF" "$backup"; then
        echo "${C_RED}[ERROR]${C_RESET} Could not back up $NGINX_CONF (sudo failed - a password may be required, which won't work non-interactively)."
        return
    fi
    echo "[NGINX] Backed up to $backup"

    stripped="$(mktemp)"
    tmpfile="$(mktemp)"
    strip_marked_block "$NGINX_CONF" "$NGINX_BLOCK_BEGIN" "$NGINX_BLOCK_END" > "$stripped"
    head -n -1 "$stripped" > "$tmpfile"
    nginx_block >> "$tmpfile"
    echo "}" >> "$tmpfile"
    install_nginx_conf_checked "$tmpfile" "$backup" || true
    rm -f "$stripped" "$tmpfile"
}

function offer_nginx_patch_for {
    # One site file ($1). NGINX_CONF is local, so everything called from here (nginx_block's
    # callers, install_nginx_conf_checked, print_nginx_instructions, ...) works on this site.
    local NGINX_CONF="$1"
    if [ ! -f "$NGINX_CONF" ]; then
        echo "[NGINX] $NGINX_CONF not found."
        print_nginx_instructions
        return
    fi

    if grep -qF "$NGINX_BLOCK_BEGIN" "$NGINX_CONF" 2>/dev/null; then
        if grep -qF "$NGINX_NOCACHE_MARK" "$NGINX_CONF" 2>/dev/null; then
            echo "[NGINX] $NGINX_CONF already has the BBox Launchpad block, skipping."
        else
            offer_nginx_block_upgrade
        fi
        return
    fi

    if grep -q "location /bbox/" "$NGINX_CONF" 2>/dev/null; then
        echo "[NGINX] $NGINX_CONF already has a /bbox/ location block (pre-existing/unmarked), skipping."
        if ! grep -qF "$NGINX_NOCACHE_MARK" "$NGINX_CONF" 2>/dev/null; then
            echo "[NGINX] It has no no-cache rule for index.html. To stop browsers keeping an old UI after"
            echo "[NGINX] an update, add this next to your /bbox/ block, then: sudo nginx -t && sudo systemctl reload nginx"
            echo "[NGINX]     location = /bbox/index.html {"
            echo "[NGINX]         alias ${UI_DEST}/index.html;"
            echo "[NGINX]         add_header Cache-Control \"no-cache\";"
            echo "[NGINX]     }"
        fi
        return
    fi

    echo "[NGINX] Found $NGINX_CONF without a /bbox/ location block."
    echo "[NGINX] This block would be added just before the file's final closing brace:"
    nginx_block

    local last_line
    last_line="$(tail -n 1 "$NGINX_CONF" | tr -d '[:space:]')"
    if [ "$last_line" != "}" ]; then
        echo "[NGINX] Could not confidently locate the end of the server block (last line isn't a lone '}')."
        echo "[NGINX] Skipping automatic edit."
        print_nginx_instructions
        return
    fi

    if ask_yes_no "[NGINX] Add it now (backs up the file first)? [y/N] " "n"; then
        local backup tmpfile
        backup="$NGINX_BACKUP_DIR/$(basename "$NGINX_CONF").bak-$(date +%Y%m%d-%H%M%S)"
        if ! sudo cp "$NGINX_CONF" "$backup"; then
            echo "${C_RED}[ERROR]${C_RESET} Could not back up $NGINX_CONF (sudo failed - a password may be required, which won't work non-interactively)."
            print_nginx_instructions
            return
        fi
        echo "[NGINX] Backed up to $backup"

        tmpfile="$(mktemp)"
        head -n -1 "$NGINX_CONF" > "$tmpfile"
        nginx_block >> "$tmpfile"
        echo "}" >> "$tmpfile"

        if ! sudo cp "$tmpfile" "$NGINX_CONF"; then
            echo "${C_RED}[ERROR]${C_RESET} Could not write $NGINX_CONF (sudo failed - a password may be required, which won't work non-interactively)."
            rm -f "$tmpfile"
            print_nginx_instructions
            return
        fi
        rm -f "$tmpfile"

        if sudo nginx -t; then
            if sudo systemctl reload nginx; then
                echo "[NGINX] Reloaded."
            else
                echo "${C_RED}[ERROR]${C_RESET} Could not reload nginx (sudo failed). Restoring backup."
                sudo cp "$backup" "$NGINX_CONF" || cp "$backup" "$NGINX_CONF"
            fi
        else
            echo "${C_RED}[ERROR]${C_RESET} nginx -t failed, restoring backup."
            sudo cp "$backup" "$NGINX_CONF" || cp "$backup" "$NGINX_CONF"
        fi
    else
        echo "[NGINX] Skipped."
        print_nginx_instructions
    fi
}

function offer_remove_nginx_block_for {
    local NGINX_CONF="$1"
    if [ ! -f "$NGINX_CONF" ] || ! grep -qF "$NGINX_BLOCK_BEGIN" "$NGINX_CONF" 2>/dev/null; then
        echo "[NGINX] No BBox Launchpad block (added by this installer) found in $NGINX_CONF, nothing to remove."
        return
    fi

    echo "[NGINX] Found the BBox Launchpad block in $NGINX_CONF."
    if ! block_is_intact "$NGINX_CONF" "$NGINX_BLOCK_BEGIN" "$NGINX_BLOCK_END"; then
        explain_unterminated_block "[NGINX]" "$NGINX_CONF" "$NGINX_BLOCK_END"
        return
    fi
    if ! ask_yes_no "[NGINX] Remove it now (backs up the file first)? [y/N] " "n"; then
        echo "[NGINX] Skipped."
        return
    fi

    local backup tmpfile
    backup="$NGINX_BACKUP_DIR/$(basename "$NGINX_CONF").bak-$(date +%Y%m%d-%H%M%S)"
    if ! sudo cp "$NGINX_CONF" "$backup"; then
        echo "${C_RED}[ERROR]${C_RESET} Could not back up $NGINX_CONF (sudo failed - a password may be required, which won't work non-interactively)."
        return
    fi
    echo "[NGINX] Backed up to $backup"

    tmpfile="$(mktemp)"
    strip_marked_block "$NGINX_CONF" "$NGINX_BLOCK_BEGIN" "$NGINX_BLOCK_END" > "$tmpfile"

    if ! sudo cp "$tmpfile" "$NGINX_CONF"; then
        echo "${C_RED}[ERROR]${C_RESET} Could not write $NGINX_CONF (sudo failed)."
        rm -f "$tmpfile"
        return
    fi
    rm -f "$tmpfile"

    if sudo nginx -t; then
        if sudo systemctl reload nginx; then
            echo "[NGINX] Removed and reloaded."
        else
            echo "${C_RED}[ERROR]${C_RESET} Could not reload nginx (sudo failed). Restoring backup."
            sudo cp "$backup" "$NGINX_CONF" || cp "$backup" "$NGINX_CONF"
        fi
    else
        echo "${C_RED}[ERROR]${C_RESET} nginx -t failed, restoring backup."
        sudo cp "$backup" "$NGINX_CONF" || cp "$backup" "$NGINX_CONF"
    fi
}

function remind_nginx_missing_blocks {
    # After the nginx step: a plain line for every web-client site that still has no /bbox/
    # block (declined, no tty on an unattended Moonraker update, or a failed edit that was
    # restored). Not a prompt, so it is safe unattended and shows in the update log. A site
    # that has the block says where the UI is.
    local f port label
    while IFS= read -r f; do
        [ -f "$f" ] || continue
        port="$(nginx_site_port "$f")"
        label="$(nginx_kind_label "$(nginx_site_kind "$f")")"
        if grep -qF "$NGINX_BLOCK_BEGIN" "$f" 2>/dev/null || grep -q "location /bbox/" "$f" 2>/dev/null; then
            echo "[NGINX] $label (port $port): $(basename "$f") has a /bbox/ block."
        else
            echo "[NGINX] Reminder: $label (port $port) has no /bbox/ block yet, so /bbox/ on port $port shows $label itself, not the BBox Launchpad panel."
            echo "[NGINX] Run $INSTALL_PATH/install.sh from a terminal and choose Update to add it."
        fi
    done <<< "$(nginx_client_sites)"
}

function offer_nginx_patch {
    # Every web-client site (Mainsail, Fluidd, ...), one confirmation, backup and reload
    # each: a failure restores only that site and the next one is still offered.
    local f
    # fd 3, not stdin: sudo and friends inside must not be able to eat the rest of the list.
    while IFS= read -r f <&3; do
        offer_nginx_patch_for "$f"
    done 3<<< "$(nginx_client_sites)"
    remind_nginx_missing_blocks
}

function offer_remove_nginx_block {
    local f
    # fd 3, not stdin: sudo and friends inside must not be able to eat the rest of the list.
    while IFS= read -r f <&3; do
        offer_remove_nginx_block_for "$f"
    done 3<<< "$(nginx_client_sites)"
}

function moonraker_block {
    cat <<EOF
[update_manager BBox-Launchpad]
type: git_repo
channel: dev
path: ${INSTALL_PATH}
origin: ${REPO_URL}
managed_services: klipper
primary_branch: main
install_script: install.sh
EOF
}

# After a restart request. Moonraker can take several seconds to stop (a running
# update check holds it), so poll for up to a minute rather than checking once.
function wait_for_moonraker {
    local waited=3
    sleep 3
    until curl -sf --max-time 5 http://localhost:7125/server/info > /dev/null 2>&1; do
        if [ "$waited" -ge 60 ]; then
            return 1
        fi
        sleep 2
        waited=$((waited + 2))
    done
}

function print_moonraker_instructions {
    echo "[MOONRAKER] Add the following to moonraker.conf, then restart Moonraker"
    echo "[MOONRAKER] (sudo systemctl restart moonraker):"
    echo ""
    moonraker_block
    echo ""
}

function offer_moonraker_patch {
    if [ ! -f "$MOONRAKER_CONF" ]; then
        echo "[MOONRAKER] $MOONRAKER_CONF not found."
        print_moonraker_instructions
        return
    fi

    if grep -q "^\[update_manager BBox-Launchpad\]" "$MOONRAKER_CONF" 2>/dev/null; then
        echo "[MOONRAKER] $MOONRAKER_CONF already configured for BBox-Launchpad, skipping."
        return
    fi

    echo "[MOONRAKER] Found $MOONRAKER_CONF without a BBox-Launchpad update_manager entry."
    echo "[MOONRAKER] This section would be appended to the end of the file:"
    echo ""
    moonraker_block
    echo ""

    if ask_yes_no "[MOONRAKER] Add it now (backs up the file first)? [Y/n] " "y"; then
        local backup
        backup="${MOONRAKER_CONF}.bak-$(date +%Y%m%d-%H%M%S)"
        cp "$MOONRAKER_CONF" "$backup"
        echo "[MOONRAKER] Backed up to $backup"

        {
            echo ""
            moonraker_block
        } >> "$MOONRAKER_CONF"

        echo "[MOONRAKER] Restarting Moonraker to apply..."
        curl -sf -X POST 'http://localhost:7125/machine/services/restart?service=moonraker' > /dev/null || true
        if wait_for_moonraker; then
            echo "[MOONRAKER] Added and restarted successfully."
        else
            echo "${C_RED}[ERROR]${C_RESET} Moonraker did not come back up, restoring backup."
            cp "$backup" "$MOONRAKER_CONF"
            curl -sf -X POST 'http://localhost:7125/machine/services/restart?service=moonraker' > /dev/null || true
            echo "${C_RED}[ERROR]${C_RESET} If Moonraker still isn't responding, SSH in and run: sudo systemctl restart moonraker"
        fi
    else
        echo "[MOONRAKER] Skipped."
        print_moonraker_instructions
    fi
}

function offer_remove_moonraker_entry {
    if [ ! -f "$MOONRAKER_CONF" ] || ! grep -q "^\[update_manager BBox-Launchpad\]" "$MOONRAKER_CONF" 2>/dev/null; then
        echo "[MOONRAKER] No BBox-Launchpad update_manager entry found in $MOONRAKER_CONF, nothing to remove."
        return
    fi

    echo "[MOONRAKER] Found the BBox-Launchpad update_manager entry in $MOONRAKER_CONF."
    if ! ask_yes_no "[MOONRAKER] Remove it now (backs up the file first)? [y/N] " "n"; then
        echo "[MOONRAKER] Skipped."
        return
    fi

    local backup tmpfile
    backup="${MOONRAKER_CONF}.bak-$(date +%Y%m%d-%H%M%S)"
    cp "$MOONRAKER_CONF" "$backup"
    echo "[MOONRAKER] Backed up to $backup"

    tmpfile="$(mktemp)"
    awk '
        /^\[update_manager BBox-Launchpad\]/ { skip=1; next }
        skip==1 && /^\[/ { skip=0 }
        skip!=1 { print }
    ' "$MOONRAKER_CONF" > "$tmpfile"
    cp "$tmpfile" "$MOONRAKER_CONF"
    rm -f "$tmpfile"

    echo "[MOONRAKER] Removed. Restarting Moonraker to apply..."
    curl -sf -X POST 'http://localhost:7125/machine/services/restart?service=moonraker' > /dev/null || true
    if wait_for_moonraker; then
        echo "[MOONRAKER] Removed and restarted successfully."
    else
        echo "${C_RED}[ERROR]${C_RESET} Moonraker did not come back up, restoring backup."
        cp "$backup" "$MOONRAKER_CONF"
        curl -sf -X POST 'http://localhost:7125/machine/services/restart?service=moonraker' > /dev/null || true
        echo "${C_RED}[ERROR]${C_RESET} If Moonraker still isn't responding, SSH in and run: sudo systemctl restart moonraker"
    fi
}

# --- Mainsail integration ----------------------------------------------
# BBox Launchpad rocket silhouette (single path, 24x24). navi.json takes raw SVG
# path data, not an mdi-* icon name.
NAVI_ICON="M11.99 1C11.86 1.08 11.77 1.08 11.6 1.24C11.42 1.41 11.21 1.58 10.94 1.98C10.67 2.37 10.24 3 9.95 3.62C9.66 4.24 9.38 5.04 9.22 5.71C9.06 6.38 8.99 6.85 8.99 7.63C8.99 8.41 9.05 9.41 9.22 10.41C9.39 11.4 9.75 12.55 10.02 13.62C10.54 13.61 11.04 13.59 11.56 13.57C11.62 12.99 11.66 12.17 11.73 11.82C11.8 11.47 11.9 11.59 11.99 11.47C12.08 11.59 12.19 11.47 12.26 11.82C12.33 12.17 12.37 12.99 12.43 13.57C12.94 13.59 13.45 13.61 13.97 13.62C14.23 12.55 14.6 11.4 14.77 10.41C14.94 9.41 15 8.41 15 7.63C15 6.85 14.93 6.38 14.77 5.71C14.61 5.04 14.32 4.24 14.04 3.62C13.75 3 13.32 2.37 13.05 1.98C12.77 1.58 12.57 1.41 12.39 1.24C12.21 1.08 12.12 1.08 11.99 1ZM10.7 6.75a1.3 1.3 0 1 1 2.6 0a1.3 1.3 0 1 1 -2.6 0ZM8.61 9.01C8.85 10.21 9.09 11.41 9.34 12.61C8.94 12.85 8.62 12.97 8.15 13.35C7.68 13.72 7.06 14.38 6.51 14.89C6.47 14.81 6.42 15.05 6.4 14.65C6.38 14.24 6.37 13.03 6.41 12.44C6.44 11.85 6.45 11.5 6.61 11.08C6.77 10.67 7.03 10.3 7.36 9.95C7.7 9.61 8.19 9.32 8.61 9.01ZM15.38 9.01C15.14 10.21 14.9 11.41 14.65 12.61C15.05 12.85 15.37 12.97 15.83 13.35C16.31 13.72 16.93 14.38 17.47 14.89C17.51 14.81 17.57 15.05 17.59 14.65C17.6 14.24 17.62 13.03 17.58 12.44C17.55 11.85 17.54 11.5 17.38 11.08C17.21 10.67 16.96 10.3 16.63 9.95C16.29 9.61 15.79 9.32 15.38 9.01ZM10.13 14.86C10.2 14.86 10.29 14.89 10.36 14.9C10.38 14.95 10.38 14.69 10.42 15.04C10.46 15.39 10.52 16.33 10.6 17.02C10.69 17.72 10.85 18.62 10.93 19.23C11 19.83 11.02 20.06 11.04 20.64C11.06 21.22 11.04 22.32 11.03 22.68C11.03 23.03 11 22.75 10.99 22.79C10.95 22.81 11.26 22.82 10.87 22.85C10.47 22.89 9 22.98 8.61 23C8.22 23.02 8.56 22.97 8.53 22.96C8.53 22.92 8.43 23.13 8.53 22.85C8.63 22.56 8.97 21.76 9.13 21.26C9.27 20.77 9.34 20.32 9.43 19.85C9.51 19.38 9.55 19.24 9.62 18.44C9.71 17.63 9.87 15.63 9.93 15.04C9.99 14.46 9.95 14.97 9.96 14.93C10.02 14.91 10.07 14.86 10.13 14.86ZM11.99 14.38C11.79 14.38 11.58 14.39 11.38 14.39C11.34 14.46 11.26 14.1 11.28 14.59C11.3 15.08 11.37 16.24 11.49 17.36C11.6 18.48 11.82 20 11.99 21.31C12.16 20 12.38 18.48 12.5 17.36C12.62 16.24 12.69 15.08 12.71 14.59C12.72 14.1 12.64 14.46 12.61 14.39C12.41 14.39 12.2 14.38 11.99 14.38ZM13.86 14.86C13.79 14.86 13.7 14.89 13.63 14.9C13.61 14.95 13.61 14.69 13.57 15.04C13.53 15.39 13.47 16.33 13.39 17.02C13.3 17.72 13.14 18.62 13.06 19.23C12.99 19.83 12.97 20.06 12.95 20.64C12.93 21.22 12.94 22.32 12.96 22.68C12.96 23.03 12.98 22.75 13 22.79C13.04 22.81 12.72 22.82 13.12 22.85C13.52 22.89 14.99 22.98 15.38 23C15.77 23.02 15.43 22.97 15.46 22.96C15.46 22.92 15.56 23.13 15.46 22.85C15.36 22.56 15.01 21.76 14.86 21.26C14.71 20.77 14.65 20.32 14.56 19.85C14.48 19.38 14.44 19.24 14.36 18.44C14.28 17.63 14.12 15.63 14.06 15.04C14 14.46 14.04 14.97 14.02 14.93C13.97 14.91 13.92 14.86 13.86 14.86Z"

function mainsail_webcam_block {
    cat <<EOF
${WEBCAM_SECTION}
enabled: True
service: iframe
stream_url: /bbox/?embed=1
aspect_ratio: 4:3
location: printer
icon: mdiPrinter3dNozzle
EOF
}

function navi_entry_preview {
    cat <<EOF
  {
    "title": "${NAVI_TITLE}",
    "href": "/cam",
    "position": 35,
    "icon": "${NAVI_ICON}"
  }
EOF
}

function print_mainsail_instructions {
    echo "[MAINSAIL] To add the sidebar entry by hand, create ${NAVI_JSON}"
    echo "[MAINSAIL] containing a JSON array with this entry:"
    echo ""
    navi_entry_preview
    echo ""
    echo "[MAINSAIL] And add this section to moonraker.conf, then restart Moonraker:"
    echo ""
    mainsail_webcam_block
    echo ""
}

# The embedded view: a Mainsail "webcam" using its iframe service, pointed at
# the BBox Launchpad panel. This is the only supported way to render a custom page inside
# Mainsail's own chrome - a navi.json entry renders as a plain <a href> and
# navigates away from Mainsail entirely.
#
# Note this section is read-only in Mainsail's UI: Moonraker refuses POST and
# DELETE for webcams with source == "config". To retune aspect_ratio, edit it
# here and restart Moonraker.
function offer_mainsail_webcam_patch {
    if [ ! -f "$MOONRAKER_CONF" ]; then
        echo "[MAINSAIL] $MOONRAKER_CONF not found, skipping the embedded view."
        return
    fi

    if grep -q '^\[webcam BBox Launchpad\]' "$MOONRAKER_CONF" 2>/dev/null; then
        echo "[MAINSAIL] $MOONRAKER_CONF already has the BBox Launchpad webcam section, skipping."
        return
    fi

    echo "[MAINSAIL] The BBox Launchpad panel can render inside Mainsail's window as an embedded panel."
    echo "[MAINSAIL] This section would be appended to $MOONRAKER_CONF:"
    echo ""
    mainsail_webcam_block
    echo ""

    if ! ask_yes_no "[MAINSAIL] Add it now (backs up the file first)? [Y/n] " "y"; then
        echo "[MAINSAIL] Skipped."
        return
    fi

    local backup
    backup="${MOONRAKER_CONF}.bak-$(date +%Y%m%d-%H%M%S)"
    cp "$MOONRAKER_CONF" "$backup"
    echo "[MAINSAIL] Backed up to $backup"

    {
        echo ""
        mainsail_webcam_block
    } >> "$MOONRAKER_CONF"

    echo "[MAINSAIL] Restarting Moonraker to apply..."
    curl -sf -X POST 'http://localhost:7125/machine/services/restart?service=moonraker' > /dev/null || true
    if wait_for_moonraker; then
        echo "[MAINSAIL] Embedded view registered. It appears on Mainsail's Webcam page."
        # Registering a webcam makes Mainsail's built-in "Webcam" nav entry appear
        # (showInNavi hides it only at webcamCount == 0), so users end up with two
        # sidebar entries pointing at the same page. Visibility is per-browser UI
        # state, not a file this installer can write.
        echo "[MAINSAIL] Tip: Mainsail now shows both a 'Webcam' and a 'BBox Launchpad'"
        echo "[MAINSAIL] sidebar entry for the same page. Hide the 'Webcam' one under"
        echo "[MAINSAIL] Settings -> Interface -> Navigation if you only want ours."
    else
        echo "${C_RED}[ERROR]${C_RESET} Moonraker did not come back up, restoring backup."
        cp "$backup" "$MOONRAKER_CONF"
        curl -sf -X POST 'http://localhost:7125/machine/services/restart?service=moonraker' > /dev/null || true
        echo "${C_RED}[ERROR]${C_RESET} If Moonraker still isn't responding, SSH in and run: sudo systemctl restart moonraker"
    fi
}

function offer_remove_mainsail_webcam {
    if [ ! -f "$MOONRAKER_CONF" ] || ! grep -q '^\[webcam BBox Launchpad\]' "$MOONRAKER_CONF" 2>/dev/null; then
        echo "[MAINSAIL] No BBox Launchpad webcam section found in $MOONRAKER_CONF, nothing to remove."
        return
    fi

    echo "[MAINSAIL] Found the BBox Launchpad webcam section in $MOONRAKER_CONF."
    if ! ask_yes_no "[MAINSAIL] Remove it now (backs up the file first)? [y/N] " "n"; then
        echo "[MAINSAIL] Skipped."
        return
    fi

    local backup tmpfile
    backup="${MOONRAKER_CONF}.bak-$(date +%Y%m%d-%H%M%S)"
    cp "$MOONRAKER_CONF" "$backup"
    echo "[MAINSAIL] Backed up to $backup"

    tmpfile="$(mktemp)"
    awk '
        /^\[webcam BBox Launchpad\]/ { skip=1; next }
        skip==1 && /^\[/ { skip=0 }
        skip!=1 { print }
    ' "$MOONRAKER_CONF" > "$tmpfile"
    cp "$tmpfile" "$MOONRAKER_CONF"
    rm -f "$tmpfile"

    echo "[MAINSAIL] Removed. Restarting Moonraker to apply..."
    curl -sf -X POST 'http://localhost:7125/machine/services/restart?service=moonraker' > /dev/null || true
    if wait_for_moonraker; then
        echo "[MAINSAIL] Removed and restarted successfully."
    else
        echo "${C_RED}[ERROR]${C_RESET} Moonraker did not come back up, restoring backup."
        cp "$backup" "$MOONRAKER_CONF"
        curl -sf -X POST 'http://localhost:7125/machine/services/restart?service=moonraker' > /dev/null || true
        echo "${C_RED}[ERROR]${C_RESET} If Moonraker still isn't responding, SSH in and run: sudo systemctl restart moonraker"
    fi
}

# navi.json is a JSON array Mainsail merges into its own navigation, so the
# marker-block convention used for printer.cfg/nginx doesn't apply here. Our
# entry is identified by its "title" instead, which keeps this idempotent and
# leaves any hand-added entries alone.
function offer_mainsail_navi_patch {
    if [ ! -d "$CONFIG_PATH" ]; then
        echo "[MAINSAIL] $CONFIG_PATH not found, skipping the sidebar entry."
        return
    fi

    if [ -f "$NAVI_JSON" ] && grep -qF "\"$NAVI_TITLE\"" "$NAVI_JSON" 2>/dev/null; then
        echo "[MAINSAIL] $NAVI_JSON already has a $NAVI_TITLE entry, skipping."
        return
    fi

    if ! grep -q '^\[webcam BBox Launchpad\]' "$MOONRAKER_CONF" 2>/dev/null; then
        echo "[MAINSAIL] Skipping the sidebar entry: $MOONRAKER_CONF has no $WEBCAM_SECTION"
        echo "[MAINSAIL] section, so the entry would open an empty page."
        print_mainsail_instructions
        return
    fi

    if ! command -v python3 > /dev/null 2>&1; then
        echo "[MAINSAIL] python3 not found, cannot edit $NAVI_JSON safely."
        print_mainsail_instructions
        return
    fi

    echo "[MAINSAIL] A '$NAVI_TITLE' entry can be added to Mainsail's sidebar."
    if [ -f "$NAVI_JSON" ]; then
        echo "[MAINSAIL] This entry would be merged into the existing $NAVI_JSON:"
    else
        echo "[MAINSAIL] $NAVI_JSON would be created containing:"
    fi
    echo ""
    navi_entry_preview
    echo ""

    if ! ask_yes_no "[MAINSAIL] Add it now? [Y/n] " "y"; then
        echo "[MAINSAIL] Skipped."
        print_mainsail_instructions
        return
    fi

    local backup=""
    if [ -f "$NAVI_JSON" ]; then
        backup="${NAVI_JSON}.bak-$(date +%Y%m%d-%H%M%S)"
        cp "$NAVI_JSON" "$backup"
        echo "[MAINSAIL] Backed up to $backup"
    fi

    mkdir -p "$MAINSAIL_THEME_DIR"

    if python3 - "$NAVI_JSON" "$NAVI_TITLE" "$NAVI_ICON" <<'PY'
import json, os, sys

path, title, icon = sys.argv[1], sys.argv[2], sys.argv[3]
entry = {"title": title, "href": "/cam", "position": 35, "icon": icon}

data = []
if os.path.exists(path):
    with open(path) as fh:
        data = json.load(fh)
    if not isinstance(data, list):
        sys.stderr.write("navi.json is not a JSON array\n")
        raise SystemExit(1)

data = [e for e in data
        if not (isinstance(e, dict) and e.get("title") == title)]
data.append(entry)

with open(path, "w") as fh:
    json.dump(data, fh, indent=2)
    fh.write("\n")
PY
    then
        echo "[MAINSAIL] Sidebar entry written to $NAVI_JSON"
        echo "[MAINSAIL] Hard-reload Mainsail in your browser to pick it up."
    else
        echo "${C_RED}[ERROR]${C_RESET} Could not write $NAVI_JSON."
        if [ -n "$backup" ]; then
            cp "$backup" "$NAVI_JSON"
            echo "${C_RED}[ERROR]${C_RESET} Restored $backup"
        fi
        print_mainsail_instructions
    fi
}

function offer_remove_mainsail_navi {
    if [ ! -f "$NAVI_JSON" ] || ! grep -qF "\"$NAVI_TITLE\"" "$NAVI_JSON" 2>/dev/null; then
        echo "[MAINSAIL] No $NAVI_TITLE entry found in $NAVI_JSON, nothing to remove."
        return
    fi

    if ! command -v python3 > /dev/null 2>&1; then
        echo "[MAINSAIL] python3 not found; remove the $NAVI_TITLE entry from $NAVI_JSON by hand."
        return
    fi

    echo "[MAINSAIL] Found the $NAVI_TITLE entry in $NAVI_JSON."
    if ! ask_yes_no "[MAINSAIL] Remove it now (backs up the file first)? [y/N] " "n"; then
        echo "[MAINSAIL] Skipped."
        return
    fi

    local backup
    backup="${NAVI_JSON}.bak-$(date +%Y%m%d-%H%M%S)"
    cp "$NAVI_JSON" "$backup"
    echo "[MAINSAIL] Backed up to $backup"

    # Drops the file entirely if ours was the only entry, so an empty array
    # isn't left behind for Mainsail to fetch.
    if python3 - "$NAVI_JSON" "$NAVI_TITLE" <<'PY'
import json, os, sys

path, title = sys.argv[1], sys.argv[2]
with open(path) as fh:
    data = json.load(fh)
if not isinstance(data, list):
    sys.stderr.write("navi.json is not a JSON array\n")
    raise SystemExit(1)

data = [e for e in data
        if not (isinstance(e, dict) and e.get("title") == title)]

if data:
    with open(path, "w") as fh:
        json.dump(data, fh, indent=2)
        fh.write("\n")
else:
    os.remove(path)
PY
    then
        rmdir "$MAINSAIL_THEME_DIR" 2>/dev/null || true
        echo "[MAINSAIL] Removed the $NAVI_TITLE sidebar entry."
    else
        echo "${C_RED}[ERROR]${C_RESET} Could not edit $NAVI_JSON, restoring backup."
        cp "$backup" "$NAVI_JSON"
    fi
}

function printer_cfg_block {
    cat <<'EOF'
#--[ Begin: BBox Launchpad config files ]-----------------------------------------------
[include bbox_toolchanger/bt_base.cfg]
[include bbox_toolchanger/bt_utils.cfg]

# The Setup pages in the BBox Launchpad panel fill in bt_config/bt_customize.cfg (open Setup > Checklist)
[include bt_config/bt_customize.cfg]

# Machine-written calibration results (tool offsets, eddy baselines). Created on
# demand by the first calibration save - do not create it by hand. The '*' is what
# lets Klipper tolerate the file not existing yet: a plain missing include is fatal,
# a glob matching nothing is not. It must stay AFTER bt_customize.cfg, because a
# later include overrides an earlier one.
[include bt_config/bt_tool_offsets*.cfg]

[bbox_toolchanger]
#--[ End: BBox Launchpad config files ]-------------------------------------------------
EOF
}

function offer_printer_cfg_tool_offsets_include {
    # Upgrade path for an install that predates bt_tool_offsets.cfg. A printer
    # whose block is already marked (or whose required lines pre-exist unmarked)
    # is skipped wholesale by offer_printer_cfg_patch, so without this the new
    # include would never appear on an existing printer - and calibration saves
    # would silently keep writing into bt_customize.cfg.
    local printer_cfg="$CONFIG_PATH/printer.cfg"
    local line='[include bt_config/bt_tool_offsets*.cfg]'

    [ -f "$printer_cfg" ] || return 0

    # Any include resolving to bt_tool_offsets.cfg counts, glob or not.
    if grep -qE '^\s*\[include\s+\S*bt_tool_offsets\*?\.cfg\]' "$printer_cfg" 2>/dev/null; then
        return 0
    fi

    # Anchor on the bt_customize.cfg include: the new line must land after it.
    local anchor
    anchor="$(grep -nE '^\s*\[include\s+\S*bt_customize\.cfg\]' "$printer_cfg" 2>/dev/null | tail -n 1 | cut -d: -f1)" || true
    if [ -z "$anchor" ]; then
        echo "[PRINTER.CFG] Could not find the bt_customize.cfg include; add this line after it yourself:"
        echo "    $line"
        return 0
    fi

    echo "[PRINTER.CFG] This install predates the machine-written offsets file."
    echo "[PRINTER.CFG] This line would be added directly after line $anchor's bt_customize.cfg include:"
    echo ""
    echo "    $line"
    echo ""
    echo "[PRINTER.CFG] It must sit after bt_customize.cfg (a later include overrides an"
    echo "[PRINTER.CFG] earlier one). The file itself is created on demand by the first"
    echo "[PRINTER.CFG] calibration save; the '*' is what lets Klipper tolerate its absence."
    echo ""

    if ask_yes_no "[PRINTER.CFG] Add it now (backs up the file first)? [Y/n] " "y"; then
        local backup
        backup="${printer_cfg}.bak-$(date +%Y%m%d-%H%M%S)"
        cp "$printer_cfg" "$backup"
        echo "[PRINTER.CFG] Backed up to $backup"
        local tmpfile
        tmpfile="$(mktemp)"
        awk -v n="$anchor" -v ins="$line" \
            'NR==n { print; print ins; next } { print }' "$printer_cfg" > "$tmpfile"
        cat "$tmpfile" > "$printer_cfg"
        rm -f "$tmpfile"
        echo "[PRINTER.CFG] Added."
    else
        echo "[PRINTER.CFG] Skipped - calibration saves will keep writing into bt_customize.cfg."
    fi
}

function print_printer_cfg_instructions {
    echo "[PRINTER.CFG] Add the following to your printer.cfg:"
    echo ""
    printer_cfg_block
    echo ""
}

function offer_printer_cfg_patch {
    local printer_cfg="$CONFIG_PATH/printer.cfg"

    if [ ! -f "$printer_cfg" ]; then
        echo "[PRINTER.CFG] $printer_cfg not found."
        print_printer_cfg_instructions
        return
    fi

    if grep -qF "$PRINTER_CFG_BEGIN" "$printer_cfg" 2>/dev/null; then
        echo "[PRINTER.CFG] $printer_cfg already has the BBox Launchpad block, skipping."
        offer_printer_cfg_tool_offsets_include
        return
    fi

    local have_base=0 have_utils=0 have_customize=0 have_section=0
    # `|| true` on each: under `set -e`, a bare `grep ... && var=1` statement
    # (not part of an if/&&/! condition) would abort the whole script the
    # moment the grep doesn't match - which is the common case (a fresh
    # printer.cfg has none of these yet).
    grep -qE '^\s*\[include\s+bbox_toolchanger/bt_base\.cfg\]' "$printer_cfg" 2>/dev/null && have_base=1 || true
    grep -qE '^\s*\[include\s+bbox_toolchanger/bt_utils\.cfg\]' "$printer_cfg" 2>/dev/null && have_utils=1 || true
    grep -qE '^\s*\[include\s+bt_config/bt_customize\.cfg\]' "$printer_cfg" 2>/dev/null && have_customize=1 || true
    grep -qE '^\[bbox_toolchanger\]' "$printer_cfg" 2>/dev/null && have_section=1 || true
    local have_count=$((have_base + have_utils + have_customize + have_section))

    if [ "$have_count" -eq 4 ]; then
        echo "[PRINTER.CFG] $printer_cfg already has all required lines (pre-existing, unmarked), skipping."
        offer_printer_cfg_tool_offsets_include
        return
    fi

    if [ "$have_count" -gt 0 ]; then
        echo "[PRINTER.CFG] $printer_cfg has some but not all required lines - leaving it alone to avoid duplicating anything."
        echo "[PRINTER.CFG] Missing:"
        [ "$have_base" -eq 0 ] && echo "    [include bbox_toolchanger/bt_base.cfg]" || true
        [ "$have_utils" -eq 0 ] && echo "    [include bbox_toolchanger/bt_utils.cfg]" || true
        [ "$have_customize" -eq 0 ] && echo "    [include bt_config/bt_customize.cfg]" || true
        [ "$have_section" -eq 0 ] && echo "    [bbox_toolchanger]" || true
        echo ""
        return
    fi

    local has_save_config=false
    grep -qE "$SAVE_CONFIG_MARKER_PATTERN" "$printer_cfg" 2>/dev/null && has_save_config=true || true

    echo "[PRINTER.CFG] $printer_cfg is missing the BBox Launchpad config block."
    if [ "$has_save_config" = true ]; then
        echo "[PRINTER.CFG] This block would be inserted just above the existing SAVE_CONFIG block"
        echo "[PRINTER.CFG] (Klipper requires that block stay at the very end of the file):"
    else
        echo "[PRINTER.CFG] This block would be appended to the end of the file:"
    fi
    echo ""
    printer_cfg_block
    echo ""

    if ask_yes_no "[PRINTER.CFG] Add it now (backs up the file first)? [Y/n] " "y"; then
        local backup
        backup="${printer_cfg}.bak-$(date +%Y%m%d-%H%M%S)"
        cp "$printer_cfg" "$backup"
        echo "[PRINTER.CFG] Backed up to $backup"
        printer_cfg_block | insert_before_marker_or_append "$printer_cfg" "$SAVE_CONFIG_MARKER_PATTERN"
        if [ "$has_save_config" = true ]; then
            echo "[PRINTER.CFG] Added (placed above the existing SAVE_CONFIG block)."
        else
            echo "[PRINTER.CFG] Added."
        fi
    else
        echo "[PRINTER.CFG] Skipped."
        print_printer_cfg_instructions
    fi
}

function offer_remove_printer_cfg_block {
    local printer_cfg="$CONFIG_PATH/printer.cfg"

    if [ ! -f "$printer_cfg" ] || ! grep -qF "$PRINTER_CFG_BEGIN" "$printer_cfg" 2>/dev/null; then
        echo "[PRINTER.CFG] No BBox Launchpad block (added by this installer) found in $printer_cfg, nothing to remove."
        return
    fi

    echo "[PRINTER.CFG] Found the BBox Launchpad block in $printer_cfg."
    if ! block_is_intact "$printer_cfg" "$PRINTER_CFG_BEGIN" "$PRINTER_CFG_END"; then
        explain_unterminated_block "[PRINTER.CFG]" "$printer_cfg" "$PRINTER_CFG_END"
        return
    fi
    if ! ask_yes_no "[PRINTER.CFG] Remove it now (backs up the file first)? [y/N] " "n"; then
        echo "[PRINTER.CFG] Skipped."
        return
    fi

    local backup tmpfile
    backup="${printer_cfg}.bak-$(date +%Y%m%d-%H%M%S)"
    cp "$printer_cfg" "$backup"
    echo "[PRINTER.CFG] Backed up to $backup"

    tmpfile="$(mktemp)"
    strip_marked_block "$printer_cfg" "$PRINTER_CFG_BEGIN" "$PRINTER_CFG_END" > "$tmpfile"
    cp "$tmpfile" "$printer_cfg"
    rm -f "$tmpfile"
    echo "[PRINTER.CFG] Removed."
}

function warn_prime_include_outside_block {
    # bt_prime_tools.cfg is user-owned and included by the user, usually from outside
    # our marker block. Removing bt_config/ then leaves a plain [include] of a missing
    # file, which is fatal to Klipper. Warn only; it's the user's line to edit.
    local printer_cfg="$CONFIG_PATH/printer.cfg"
    [ -f "$printer_cfg" ] || return 0
    local outside
    outside="$(strip_marked_block "$printer_cfg" "$PRINTER_CFG_BEGIN" "$PRINTER_CFG_END")" || return 0
    if printf '%s\n' "$outside" | grep -qE '^\s*\[include\s+(bt_config/)?bt_prime_tools\.cfg\]'; then
        echo "${C_YELLOW}[WARNING]${C_RESET} $printer_cfg still has an [include ...bt_prime_tools.cfg] line outside the BBox Launchpad block."
        echo "${C_YELLOW}[WARNING]${C_RESET} That file was removed with bt_config/, so Klipper will fail to start until you delete that line."
    fi
}

# --- T0's own [extruder] lines (Setup > Hotend Tools) --------------------
#
# BBox's Setup page changes T0 by writing overrides into bt_customize.cfg and
# turning the original lines off with a "#BBox# " prefix. Those overrides go
# away with BBox, so uninstall offers to turn the originals back on. Only
# [extruder] and only the options Setup overrides there: never its PID lines
# (they live in printer.cfg now, and the old ones would bring old values back),
# never the SAVE_CONFIG block, never another section.

T0_OPTIONS='heater_pin|sensor_pin|sensor_type|min_temp|min_extrude_temp|max_extrude_cross_section'

function klipper_include_specs {
    # The targets of a config file's live include lines, by Klipper's own rule:
    # cut at the first '#', the header starts at column 0 with "include ".
    awk '
        /^#\*#.*SAVE_CONFIG/ { if (root) exit }
        { sub(/\r$/, ""); i = index($0, "#"); if (i) $0 = substr($0, 1, i - 1) }
        /^\[include .*\]/ {
            sub(/^\[include +/, ""); sub(/\][^]]*$/, ""); sub(/[ \t]+$/, "")
            if ($0 != "") print
        }
    ' root="${2:-0}" "$1"
}

function klipper_config_files {
    # Prints $1 and every file its include lines pull in, each once. $2 is 1 for
    # printer.cfg. Collects into KLIPPER_FILES (newline separated).
    local file spec pattern match
    # "./" and "../" taken out (links left as they are), so a folder test works.
    file="$(realpath -ms "$1")"
    case $'\n'"$KLIPPER_FILES" in
        *$'\n'"$file"$'\n'*) return 0 ;;
    esac
    KLIPPER_FILES="${KLIPPER_FILES}${file}"$'\n'
    while IFS= read -r spec; do
        case "$spec" in
            /*) pattern="$spec" ;;
            *) pattern="$(dirname "$file")/$spec" ;;
        esac
        while IFS= read -r match; do
            [ -f "$match" ] && klipper_config_files "$match" 0
        done < <(compgen -G "$pattern" | sort)
    done < <(klipper_include_specs "$file" "${2:-0}")
    return 0
}

function is_bbox_config {
    # A file BBox ships or writes itself ($1 already normalized). A file of your
    # own that you keep in bt_config/ is not one.
    local mine
    mine="$(realpath -ms "$BT_USER_CONFIG_DIR")"
    case "$1" in
        "$(realpath -ms "$BT_SOFTWARE_DIR")"/*) return 0 ;;
        "$mine"/bt_customize.cfg|"$mine"/bt_tools.cfg|"$mine"/bt_tool_offsets.cfg) return 0 ;;
    esac
    return 1
}

function extruder_lines {
    # $1 = file, $2 = 1 for printer.cfg, $3 = "off" (lines BBox turned off),
    # "live", or "override" (live lines inside the BBox overrides block).
    # Prints "<line number><TAB><the line, without the prefix>" for the T0
    # options under a live [extruder] header.
    awk -v opts="^[ \t]*(${T0_OPTIONS})[ \t]*[:=]" -v want="$3" '
        /^#\*#.*SAVE_CONFIG/ { if (root) exit }
        { sub(/\r$/, "") }
        index($0, "#--[ BBox: overrides ]") == 1 { block = 1 }
        index($0, "#--[ End: BBox overrides ]") == 1 { block = 0 }
        index($0, "#--[ BBox: sensor bypass") == 1 { bypass = 1 }
        index($0, "#--[ end sensor bypass") == 1 { bypass = 0 }
        index($0, "#BBox# ") == 1 {
            rest = substr($0, 8)
            # A whole section BBox turned off: its lines are not [extruder]s.
            if (rest ~ /^\[/) { section = ""; next }
            if (want == "off" && !bypass && section == "extruder" && tolower(rest) ~ opts)
                print NR "\t" rest
            next
        }
        /^\[/ {
            section = $0; sub(/#.*/, "", section); sub(/^\[[ \t]*/, "", section)
            sub(/[ \t]*\][^]]*$/, "", section)
            next
        }
        section == "extruder" && tolower($0) ~ opts {
            if (want == "live" || (want == "override" && block)) print NR "\t" $0
        }
    ' root="${2:-0}" "$1"
}

function extruder_option_name {
    # "  Heater_Pin = x" -> heater_pin
    printf '%s' "$1" | sed 's/^[[:space:]]*//; s/[[:space:]]*[:=].*$//' | tr 'A-Z' 'a-z'
}

function offer_restore_extruder_lines {
    local printer_cfg customize="$BT_USER_CONFIG_DIR/bt_customize.cfg"
    printer_cfg="$(realpath -ms "$CONFIG_PATH/printer.cfg")"
    [ -f "$printer_cfg" ] || return 0

    KLIPPER_FILES=""
    klipper_config_files "$printer_cfg" 1

    local file root rel num text opt config
    config="$(realpath -ms "$CONFIG_PATH")"

    # The options of your [extruder] that already have a line Klipper reads.
    # Restoring an old line next to one could make the old value win.
    local live=""
    while IFS= read -r file; do
        [ -n "$file" ] || continue
        is_bbox_config "$file" && continue
        root=0
        [ "$file" = "$printer_cfg" ] && root=1
        while IFS=$'\t' read -r num text; do
            [ -n "$num" ] || continue
            live="${live}$(extruder_option_name "$text")"$'\t'"${file#"$config"/} line ${num}: ${text}"$'\n'
        done < <(extruder_lines "$file" "$root" live)
    done <<< "$KLIPPER_FILES"

    local found="" plan="" hits="" blocked="" other="" overrides=""
    while IFS= read -r file; do
        [ -n "$file" ] || continue
        is_bbox_config "$file" && continue
        root=0
        [ "$file" = "$printer_cfg" ] && root=1
        rel="${file#"$config"/}"
        while IFS=$'\t' read -r num text; do
            [ -n "$num" ] || continue
            opt="$(extruder_option_name "$text")"
            other="$(printf '%s' "$live" | awk -F'\t' -v o="$opt" '$1 == o { sub(/^[^\t]*\t/, ""); print; exit }')"
            if [ -n "$other" ]; then
                blocked="${blocked}    ${rel} line ${num}: ${text}"$'\n'"        (your live line: ${other})"$'\n'
                continue
            fi
            found="${found}    ${rel} line ${num}: ${text}"$'\n'
            plan="${plan}${file}"$'\t'"${num}"$'\n'
            case $'\n'"$hits" in
                *$'\n'"$file"$'\n'*) ;;
                *) hits="${hits}${file}"$'\n' ;;
            esac
        done < <(extruder_lines "$file" "$root" off)
    done <<< "$KLIPPER_FILES"

    # BBox's own files are never restored (what they hold goes with BBox), but a
    # line of yours turned off in one is worth knowing about.
    local own=""
    for file in "$customize" "$BT_USER_CONFIG_DIR/bt_tools.cfg"; do
        [ -f "$file" ] || continue
        while IFS=$'\t' read -r num text; do
            [ -n "$num" ] || continue
            own="${own}    bt_config/$(basename "$file") line ${num}: ${text}"$'\n'
        done < <(extruder_lines "$file" 0 off)
    done

    if [ -f "$customize" ]; then
        overrides="$(extruder_lines "$customize" 0 override | cut -f2- | sed 's/^/    /')"
    fi

    if [ -n "$own" ]; then
        echo "[T0] Turned off in BBox Launchpad's own files, and left that way:"
        printf '%s' "$own"
    fi
    if [ -n "$blocked" ]; then
        echo "[T0] Left turned off, because your files already set the same option:"
        printf '%s' "$blocked"
    fi

    if [ -z "$found" ]; then
        if [ -z "$own$blocked" ]; then
            echo "[T0] No [extruder] lines turned off by BBox Launchpad, nothing to restore."
        else
            echo "[T0] Nothing to restore."
        fi
        [ -n "$overrides$own$blocked" ] && warn_missing_extruder_pins "$printer_cfg"
        return 0
    fi

    echo "[T0] BBox Launchpad's Setup page turned off these lines of your [extruder] section:"
    echo ""
    printf '%s' "$found"
    echo ""
    if [ -n "$overrides" ]; then
        echo "[T0] The values BBox Launchpad has in their place now (bt_config/bt_customize.cfg):"
        echo ""
        echo "$overrides"
        echo ""
    fi
    echo "[T0] Restoring brings back the wiring from BEFORE Setup changed it. Check that it"
    echo "[T0] matches how T0 is wired now."

    if ! ask_yes_no "[T0] Restore these lines now (backs up each file first)? [Y/n] " "y"; then
        echo "[T0] Skipped. The lines listed above stay turned off (they start with \"#BBox# \")."
        warn_missing_extruder_pins "$printer_cfg"
        return 0
    fi

    local stamp backup tmpfile commands failed=0
    stamp="$(date +%Y%m%d-%H%M%S)"
    while IFS= read -r file; do
        [ -n "$file" ] || continue
        # An earlier uninstall step may have backed this file up in the same second.
        backup="${file}.bak-${stamp}-t0"
        # A file that can't be written must not stop the rest of the uninstall.
        if [ ! -w "$file" ] || ! cp "$file" "$backup" 2>/dev/null; then
            echo "${C_YELLOW}[WARNING]${C_RESET} Can't back up and write $file; its lines stay turned off."
            failed=1
            continue
        fi
        echo "[T0] Backed up to $backup"
        commands="$(printf '%s' "$plan" | awk -F'\t' -v f="$file" '$1 == f { print $2 "s/^#BBox# //" }')"
        tmpfile="$(mktemp)"
        if ! { sed "$commands" "$file" > "$tmpfile" && cat "$tmpfile" > "$file"; }; then
            echo "${C_YELLOW}[WARNING]${C_RESET} Writing $file failed. Its copy from before is $backup."
            failed=1
        fi
        rm -f "$tmpfile"
    done <<< "$hits"
    if [ "$failed" -eq 0 ]; then
        echo "[T0] Restored."
    else
        echo "[T0] Not everything was restored; see the warnings above."
    fi
    warn_missing_extruder_pins "$printer_cfg"
}

function warn_missing_extruder_pins {
    # $1 = printer.cfg, normalized. Klipper doesn't start without T0's heater and
    # sensor pins, and BBox's overrides stop being read once BBox is gone.
    local printer_cfg="$1" file root all="" outside="" missing="" inside="" opt mine text
    mine="$(realpath -ms "$BT_USER_CONFIG_DIR")"
    KLIPPER_FILES=""
    klipper_config_files "$printer_cfg" 1
    while IFS= read -r file; do
        [ -n "$file" ] || continue
        is_bbox_config "$file" && continue
        root=0
        [ "$file" = "$printer_cfg" ] && root=1
        text="$(extruder_lines "$file" "$root" live | cut -f2-)"
        all="${all}${text}"$'\n'
        case "$file" in
            "$mine"/*) ;;
            *) outside="${outside}${text}"$'\n' ;;
        esac
    done <<< "$KLIPPER_FILES"
    for opt in heater_pin sensor_pin; do
        if ! printf '%s' "$all" | grep -qiE "^[[:space:]]*${opt}[[:space:]]*[:=]"; then
            missing="$missing $opt"
        elif ! printf '%s' "$outside" | grep -qiE "^[[:space:]]*${opt}[[:space:]]*[:=]"; then
            inside="$inside $opt"
        fi
    done
    if [ -n "$missing" ]; then
        echo "${C_YELLOW}[WARNING]${C_RESET} Your [extruder] section has no${missing} outside BBox Launchpad's own files."
        echo "${C_YELLOW}[WARNING]${C_RESET} Klipper will not start until you add it, with the pins T0 is wired to now."
    fi
    if [ -n "$inside" ]; then
        echo "${C_YELLOW}[WARNING]${C_RESET} Your [extruder]${inside} is only set in a file in bt_config/."
        echo "${C_YELLOW}[WARNING]${C_RESET} Keep that folder, or move the line, or Klipper will not start."
    fi
}

function restart_klipper {
    echo "[POST-INSTALL] Restarting Klipper via Moonraker..."
    if ! curl -sf -X POST 'http://localhost:7125/machine/services/restart?service=klipper' > /dev/null; then
        echo "${C_RED}[ERROR]${C_RESET} Could not reach Moonraker to restart Klipper."
        echo "${C_RED}[ERROR]${C_RESET} Restart it yourself, e.g.: sudo systemctl restart klipper"
    fi
}

function offer_mainsail_integration {
    # The Mainsail sidebar entry and embedded view, only where Mainsail may exist: skipped
    # when the only web client found is Fluidd, which has no sidebar entries to add to.
    if ! mainsail_integration_wanted; then
        echo "[MAINSAIL] No Mainsail site found (only Fluidd): skipping the sidebar entry and embedded view."
        echo "[MAINSAIL] The BBox Launchpad panel is reached at /bbox/ on Fluidd's port."
        echo "[MAINSAIL] (Sites are found by their 'apiserver' upstream. If Mainsail is installed in a way this"
        echo "[MAINSAIL] could not see, add its sidebar entry by hand: see Installation-Details.md.)"
        return
    fi
    offer_mainsail_webcam_patch
    offer_mainsail_navi_patch
    # Moonraker's webcams are shared, so Fluidd lists the embedded view in its camera card too.
    if nginx_has_fluidd_site && grep -qF "$WEBCAM_SECTION" "$MOONRAKER_CONF" 2>/dev/null; then
        echo "[MAINSAIL] Fluidd also shows Moonraker's webcams, so the BBox Launchpad view appears in Fluidd's"
        echo "[MAINSAIL] camera card too. It needs the /bbox/ block on Fluidd's port (see the Nginx step)."
    fi
}

function do_install {
    stage_header "Linking software"
    link_extras
    link_config_cfgs

    stage_header "Config templates"
    install_examples

    stage_header "Web UI"
    install_ui

    stage_header "Nginx"
    offer_nginx_patch

    stage_header "Moonraker"
    offer_moonraker_patch

    stage_header "Mainsail integration"
    offer_mainsail_integration

    stage_header "printer.cfg"
    offer_printer_cfg_patch

    stage_header "Restart"
    restart_klipper

    echo ""
    echo "${C_GREEN}[DONE]${C_RESET} Installed to $INSTALL_PATH"
    echo "${C_GREEN}[DONE]${C_RESET} See $INSTALL_PATH/README.md for update instructions."
    remind_bt_customize_if_needed
}

function do_update {
    stage_header "Checking for updates"
    echo "[UPDATE] Checking for updates..."
    local before after
    before="$(git -C "$INSTALL_PATH" rev-parse HEAD)"
    if ! git -C "$INSTALL_PATH" pull --ff-only; then
        echo "${C_RED}[ERROR]${C_RESET} git pull failed. Resolve manually in $INSTALL_PATH."
        exit 1
    fi
    after="$(git -C "$INSTALL_PATH" rev-parse HEAD)"
    if [ "$before" = "$after" ]; then
        echo "[UPDATE] Already up to date."
    else
        echo "[UPDATE] Updated $before -> $after"
    fi

    stage_header "Linking software"
    link_extras
    link_config_cfgs

    stage_header "Config templates"
    install_examples

    stage_header "Web UI"
    install_ui

    stage_header "Nginx"
    offer_nginx_patch

    stage_header "Moonraker"
    offer_moonraker_patch

    stage_header "Mainsail integration"
    offer_mainsail_integration

    stage_header "printer.cfg"
    offer_printer_cfg_patch

    stage_header "Restart"
    restart_klipper

    echo ""
    echo "${C_GREEN}[DONE]${C_RESET} Update complete."
    remind_bt_customize_if_needed
}

function do_uninstall {
    echo ""
    echo "[UNINSTALL] This will remove BBox Launchpad from this printer."
    if ! ask_yes_no "[UNINSTALL] Continue? [y/N] " "n"; then
        echo "[UNINSTALL] Aborted."
        return
    fi

    stage_header "printer.cfg"
    offer_remove_printer_cfg_block

    stage_header "T0 wiring"
    offer_restore_extruder_lines

    stage_header "Nginx"
    offer_remove_nginx_block

    stage_header "Mainsail integration"
    offer_remove_mainsail_navi
    offer_remove_mainsail_webcam

    stage_header "Moonraker"
    offer_remove_moonraker_entry

    stage_header "Removing symlinks & UI"
    echo "[UNINSTALL] Removing extras symlinks..."
    local f target found=0
    for f in "$INSTALL_PATH"/bbox_toolchanger/*.py; do
        [ -e "$f" ] || continue
        target="$EXTRAS_PATH/$(basename "$f")"
        if [ -L "$target" ] && [ "$(readlink -f "$target")" = "$(readlink -f "$f")" ]; then
            rm -f "$target"
            found=1
        fi
    done
    # The loop above only visits files the clone still has; links left over from a renamed
    # or dropped file are dangling and need removing too.
    remove_stale_links "$EXTRAS_PATH" 'bbox*.py'
    rm -f "$EXTRAS_PATH"/__pycache__/bbox*.pyc
    if [ "$found" -eq 1 ]; then
        echo "[UNINSTALL] Removed extras symlinks."
    else
        echo "[UNINSTALL] No matching extras symlinks found."
    fi

    echo "[UNINSTALL] Removing config symlinks..."
    if [ -d "$BT_SOFTWARE_DIR" ]; then
        for f in "$INSTALL_PATH"/bbox_toolchanger/*.cfg; do
            [ -e "$f" ] || continue
            target="$BT_SOFTWARE_DIR/$(basename "$f")"
            if [ -L "$target" ] && [ "$(readlink -f "$target")" = "$(readlink -f "$f")" ]; then
                rm -f "$target"
            fi
        done
        remove_stale_links "$BT_SOFTWARE_DIR" '*.cfg'
        rmdir "$BT_SOFTWARE_DIR" 2>/dev/null || true
    fi

    remove_ui

    if [ -d "$BT_USER_CONFIG_DIR" ]; then
        if ask_yes_no "[UNINSTALL] Remove $BT_USER_CONFIG_DIR too (this may contain your customizations)? [y/N] " "n"; then
            rm -rf "$BT_USER_CONFIG_DIR"
            echo "[UNINSTALL] Removed $BT_USER_CONFIG_DIR"
            warn_prime_include_outside_block
        else
            echo "[UNINSTALL] Keeping $BT_USER_CONFIG_DIR"
        fi
    fi

    stage_header "Restart"
    restart_klipper

    echo ""
    echo "${C_GREEN}[DONE]${C_RESET} Uninstall complete."
    if [ -d "$BT_USER_CONFIG_DIR" ]; then
        echo "${C_GREEN}[DONE]${C_RESET} Kept: $BT_USER_CONFIG_DIR"
    fi
    echo "${C_GREEN}[DONE]${C_RESET} The cloned repo at $INSTALL_PATH was left in place."
    echo "${C_GREEN}[DONE]${C_RESET} Remove it yourself if you don't plan to reinstall: rm -rf $INSTALL_PATH"
}

function prompt_update_or_uninstall {
    echo ""
    echo "[MENU] An existing BBox Launchpad install was detected."
    echo "[MENU]   1) Update"
    echo "[MENU]   2) Uninstall"
    echo -n "[MENU] Choose [1/2, default 1]: "
    local choice=""
    read -r choice < /dev/tty 2>/dev/null || true
    case "$choice" in
        2) do_uninstall ;;
        *) do_update ;;
    esac
}

printf "\n${C_CYAN}${C_BOLD}=================================================${C_RESET}\n"
echo "${C_CYAN}${C_BOLD}- BBox Launchpad install script -${C_RESET}"
printf "${C_CYAN}${C_BOLD}=================================================${C_RESET}\n\n"

stage_header "Preflight checks"
preflight_checks

stage_header "Download & version"
check_download
show_version_info
detect_install_state

if [ "$INSTALLED" = true ]; then
    prompt_update_or_uninstall
else
    do_install
fi
