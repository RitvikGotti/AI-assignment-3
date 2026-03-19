import heapq

def find_shortest_paths(city_graph, source):
    dist = {c: float('inf') for c in city_graph}
    dist[source] = 0

    prev = {c: None for c in city_graph}
    pq = [(0, source)]   # (distance, city)

    while pq:
        curr_dist, curr_city = heapq.heappop(pq)

        if curr_dist != dist[curr_city]:
            continue

        for next_city in city_graph[curr_city]:
            road_len = city_graph[curr_city][next_city]
            new_dist = curr_dist + road_len

            if new_dist < dist[next_city]:
                dist[next_city] = new_dist
                prev[next_city] = curr_city
                heapq.heappush(pq, (new_dist, next_city))

    return dist, prev


def trace_path(prev_map, start, end):
    route = []
    node = end

    while node is not None:
        route.append(node)
        node = prev_map[node]

    route.reverse()

    if route and route[0] == start:
        return route
    return []


india_roads = {
    'New Delhi': {'Jaipur': 280, 'Ahmedabad': 940, 'Kolkata': 1530},
    'Jaipur': {'New Delhi': 280, 'Ahmedabad': 660},
    'Ahmedabad': {'New Delhi': 940, 'Jaipur': 660, 'Mumbai': 520},
    'Mumbai': {'Ahmedabad': 520, 'Pune': 150, 'Hyderabad': 710},
    'Pune': {'Mumbai': 150, 'Hyderabad': 560, 'Bengaluru': 840},
    'Hyderabad': {'Mumbai': 710, 'Pune': 560, 'Bengaluru': 570, 'Chennai': 630},
    'Bengaluru': {'Pune': 840, 'Hyderabad': 570, 'Chennai': 350, 'Kochi': 530},
    'Chennai': {'Hyderabad': 630, 'Bengaluru': 350, 'Kolkata': 1670},
    'Kochi': {'Bengaluru': 530},
    'Kolkata': {'New Delhi': 1530, 'Chennai': 1670}
}

start = 'Hyderabad'
end = 'New Delhi'

distances, parent = find_shortest_paths(india_roads, start)

print("Shortest distance from", start, "to", end, "=", distances[end], "km")

path = trace_path(parent, start, end)
print("Route:", " -> ".join(path))