"""Who hears whom: range, relaying and packet loss, all in one place."""
import random


def _arrives(loss):
    return random.random() >= loss


def update_neighbour_table(listener, nearby, max_range, loss):
    """Direct position messages. A dropped one keeps the last known state."""
    old, listener.memory = listener.memory, {}
    for other in nearby:
        if other is listener or listener.pos.distance_squared_to(other.pos) > max_range ** 2:
            continue
        if _arrives(loss):
            listener.memory[other.id] = (other.pos.copy(), other.vel.copy())
        elif other.id in old:
            listener.memory[other.id] = old[other.id]


def _linked(start, nodes, max_range):
    """Ids whose messages reach `start`, directly or through others."""
    found, queue = {start.id}, [start]
    while queue:
        here = queue.pop()
        for node in nodes:
            if node.id not in found and here.pos.distance_to(node.pos) <= max_range:
                found.add(node.id)
                queue.append(node)
    return found


def relay(beats, nodes, max_range, loss):
    """Yield (listener, message) for every heartbeat that gets through."""
    for node in nodes:
        linked = _linked(node, nodes, max_range)
        for beat in beats:
            if beat.sender != node.id and beat.sender in linked and _arrives(loss):
                yield node, beat
