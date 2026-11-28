"""The host-UI mapping path must load the rebuilt octomap overlay.

Without it, roslaunch resolves the vendor workspace octomap_server, which
ignores the indoor_ground ground-band parameters, so a host-UI-started mapping
run evaluates the old absolute-Z classification instead of the deployed fix.
"""

from host_ui.app.transports import ssh_ros


def test_overlay_snippet_sources_the_first_existing_candidate():
    snippet = ssh_ros.overlay_source_snippet(("/opt/test/overlay/setup.bash",))
    assert snippet.startswith('for f in "$LITE2_OCTOMAP_SETUP"')
    assert '"/opt/test/overlay/setup.bash"' in snippet
    assert 'source "$f"' in snippet
    assert 'break' in snippet
    assert snippet.index("LITE2_OCTOMAP_SETUP") < snippet.index("/opt/test/overlay")


def test_stream_sources_the_overlay_after_the_vendor_workspace():
    import inspect

    source = inspect.getsource(ssh_ros.SshRosTransport._connect)
    assert source.index("jueying_mapping_localization_ws") < source.index(
        "overlay_source_snippet()")


def test_local_stream_reuses_the_overlay_snippet():
    from host_ui.app.transports import local_ros_stream

    source = inspect_source(local_ros_stream.LocalRosStreamTransport._connect)
    assert "overlay_source_snippet()" in source
    assert source.index("jueying_mapping_localization_ws") < source.index(
        "overlay_source_snippet()")


def inspect_source(function):
    import inspect

    return inspect.getsource(function)
