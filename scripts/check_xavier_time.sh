#!/usr/bin/env bash
# Read-only time, RTC, and ROS 1 health check for Xavier.
set -u
export LC_ALL=C

before_ros=false
case "${1:-}" in
    --before-ros) before_ros=true ;;
    "") ;;
    *) printf 'Usage: %s [--before-ros]\n' "$0" >&2; exit 2 ;;
esac

result=PASS
warn() {
    if [ "$result" = PASS ]; then result=WARN; fi
}
fail() { result=FAIL; }

system_time=$(date --iso-8601=seconds 2>&1) || system_time=unavailable
timezone=$(timedatectl show -p Timezone --value 2>&1) || timezone=unavailable
if [ -z "$timezone" ] || [ "$timezone" = unavailable ]; then
    if [ -r /etc/timezone ]; then
        timezone=$(cat /etc/timezone)
    else
        timezone=$(timedatectl status 2>/dev/null | sed -n 's/^[[:space:]]*Time zone: //p')
    fi
fi
ntp_service=unavailable
ntp_sync=UNSYNCHRONIZED
rtc_status=unavailable
ros_time_status=NOT_TESTED

if systemctl is-active --quiet chrony 2>/dev/null; then
    chrony_active=active
else
    chrony_active=inactive
fi
if systemctl is-enabled --quiet chrony 2>/dev/null; then
    chrony_enabled=enabled
else
    chrony_enabled=disabled
fi
if systemctl is-active --quiet systemd-timesyncd 2>/dev/null; then
    timesyncd_active=active
else
    timesyncd_active=inactive
fi
ntp_service="chrony=$chrony_active/$chrony_enabled; systemd-timesyncd=$timesyncd_active"

if [ "$chrony_active" = active ]; then
    if timeout 3 chronyc tracking 2>/dev/null | grep -q 'Leap status.*Normal' \
            && timeout 3 chronyc -n sources 2>/dev/null | grep -Eq '^[\^=]\*[[:space:]]'; then
        ntp_sync=SYNCHRONIZED
    else
        ntp_sync="UNSYNCHRONIZED (chrony has no confirmed network synchronization)"
    fi
elif timedatectl show -p NTPSynchronized --value 2>/dev/null | grep -qx yes \
        || timedatectl status 2>/dev/null | grep -Eq 'System clock synchronized:[[:space:]]+yes'; then
    ntp_sync=SYNCHRONIZED
fi

selected_rtc=
for rtc in /sys/class/rtc/rtc*; do
    [ -r "$rtc/hctosys" ] || continue
    if [ "$(cat "$rtc/hctosys" 2>/dev/null)" = 1 ]; then
        selected_rtc=$rtc
        break
    fi
done
if [ -n "$selected_rtc" ]; then
    rtc_name=$(cat "$selected_rtc/name" 2>/dev/null || printf unknown)
    rtc_date=$(cat "$selected_rtc/date" 2>/dev/null || printf unknown)
    rtc_clock=$(cat "$selected_rtc/time" 2>/dev/null || printf unknown)
    rtc_status="$(basename "$selected_rtc"):$rtc_name $rtc_date $rtc_clock (hctosys=1)"
    rtc_epoch=$(date -u -d "$rtc_date $rtc_clock" +%s 2>/dev/null || printf '')
    system_epoch=$(date +%s 2>/dev/null || printf '')
    if [ -n "$rtc_epoch" ] && [ -n "$system_epoch" ]; then
        rtc_delta=$((system_epoch - rtc_epoch))
        [ "$rtc_delta" -lt 0 ] && rtc_delta=$((-rtc_delta))
        if [ "$rtc_delta" -gt 2 ]; then
            rtc_status="$rtc_status; system_rtc_delta=${rtc_delta}s"
            warn
        fi
    else
        warn
    fi
    if command -v hwclock >/dev/null 2>&1; then
        rtc_read=$(sudo -n hwclock --show --rtc "/dev/$(basename "$selected_rtc")" 2>&1)
        rtc_rc=$?
        if [ "$rtc_rc" -eq 0 ]; then
            rtc_status="$rtc_status; hwclock=$rtc_read"
        else
            rtc_status="$rtc_status; hwclock_unavailable=$rtc_read"
            warn
        fi
    fi
else
    rtc_status="no RTC marked hctosys=1"
    warn
fi

if [ "$before_ros" = true ]; then
    ros_time_status="NOT_TESTED (--before-ros)"
else
    if ! command -v rosparam >/dev/null 2>&1 && [ -r /opt/ros/melodic/setup.bash ]; then
        # shellcheck disable=SC1091
        source /opt/ros/melodic/setup.bash
    fi
    use_sim_time=$(timeout 5 rosparam get /use_sim_time 2>/dev/null || printf unavailable)
    if [ "$use_sim_time" = false ]; then
        ros_time_status="SYSTEM_TIME (/use_sim_time=false)"
    elif [ "$use_sim_time" = true ]; then
        ros_time_status="FAIL (/use_sim_time=true on hardware)"
        fail
    elif [ "$use_sim_time" = unavailable ] && params=$(timeout 5 rosparam list 2>/dev/null) \
            && ! printf '%s\n' "$params" | grep -qx /use_sim_time; then
        ros_time_status="SYSTEM_TIME (/use_sim_time unset, default false)"
    else
        ros_time_status="NOT_TESTED (ROS master or /use_sim_time unavailable)"
        warn
    fi
fi

year=$(date +%Y 2>/dev/null || printf 0)
if [ "$year" -lt 2020 ]; then
    fail
fi
if [ "$ntp_sync" != SYNCHRONIZED ]; then
    fail
fi

printf 'SYSTEM_TIME=%s\n' "$system_time"
printf 'TIMEZONE=%s\n' "$timezone"
printf 'NTP_SERVICE=%s\n' "$ntp_service"
printf 'NTP_SYNC_STATUS=%s\n' "$ntp_sync"
printf 'RTC_STATUS=%s\n' "$rtc_status"
printf 'ROS_TIME_STATUS=%s\n' "$ros_time_status"
printf 'RESULT=%s\n' "$result"

if [ "$result" = FAIL ]; then exit 2; fi
if [ "$result" = WARN ]; then exit 1; fi
exit 0
