# Source this file in every lab shell that participates in the Pi/laptop test.
# Arguments are the local Wi-Fi IPv4 address and the remote Wi-Fi IPv4 address.

_hanoi_lab_dds() {
    local ipv4='^([0-9]{1,3}\.){3}[0-9]{1,3}$'
    if [[ $# -ne 2 || ! $1 =~ $ipv4 || ! $2 =~ $ipv4 || $1 == "$2" ]]; then
        printf 'Usage: source lab_dds.bash LOCAL_WIFI_IP REMOTE_WIFI_IP\n' >&2
        return 2
    fi

    export ROS_DOMAIN_ID=42
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export ROS_LOCALHOST_ONLY=0
    export CYCLONEDDS_URI="<CycloneDDS><Domain Id=\"any\">
  <General><NetworkInterfaceAddress>$1</NetworkInterfaceAddress><AllowMulticast>false</AllowMulticast></General>
  <Discovery><ParticipantIndex>auto</ParticipantIndex><Peers><Peer Address=\"$1\"/><Peer Address=\"$2\"/></Peers></Discovery>
</Domain></CycloneDDS>"
}

_hanoi_lab_dds "$@"
