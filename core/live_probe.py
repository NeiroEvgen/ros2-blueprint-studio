"""
Live graph probe: watches the ROS graph for a while, prints what it saw as one JSON line, and exits.

STANDALONE: Studio sends this file's source as `python3 -u -c <source> <seconds>`, so it must not import
anything from Studio. Only the standard library at module level; rclpy is imported in main().

Output: {"nodes": [{"name": "/talker", "publishers": [["/chatter", ["std_msgs/msg/String"]]],
                    "subscribers": [...], "services": [...], "clients": [...]}]}
Snapshots are merged, so a node that starts late or exits early is still reported. Ports are never
filtered here: which ones are noise is Studio's decision.
"""
import json
import sys
import time

PROBE_NAME = "studio_live_probe"
_QUERIES = {"publishers": "get_publisher_names_and_types_by_node",
            "subscribers": "get_subscriber_names_and_types_by_node",
            "services": "get_service_names_and_types_by_node",
            "clients": "get_client_names_and_types_by_node"}


def full_name(namespace, name):
    return f"{namespace.rstrip('/')}/{name}"


def merge_snapshot(seen, graph_node):
    """Add what the graph shows right now to seen: {full name: {kind: {port: set of types}}}."""
    for name, namespace in graph_node.get_node_names_and_namespaces():
        if name == PROBE_NAME:
            continue
        ports = seen.setdefault(full_name(namespace, name), {kind: {} for kind in _QUERIES})
        for kind, query in _QUERIES.items():
            try:
                found = getattr(graph_node, query)(name, namespace)
            except Exception:  # the node left between the two calls
                continue
            for port, types in found:
                ports[kind].setdefault(port, set()).update(types)


def report(seen):
    return {"nodes": [{"name": name, **{kind: [[port, sorted(types)] for port, types in sorted(ports[kind].items())]
                                        for kind in _QUERIES}}
                      for name, ports in sorted(seen.items())]}


def main():
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 10.0
    import rclpy
    rclpy.init()
    graph_node = rclpy.create_node(PROBE_NAME)
    seen = {}
    try:
        deadline = time.monotonic() + seconds
        while time.monotonic() < deadline:
            merge_snapshot(seen, graph_node)
            time.sleep(0.1)     # a client that makes one call lives for less than a second
    finally:
        graph_node.destroy_node()
        rclpy.shutdown()
    print(json.dumps(report(seen)), flush=True)


if __name__ == "__main__":
    main()
