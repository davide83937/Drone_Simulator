import heapq
import math

from PathPlanning.getObstacles import get_obstacles_path_manager


class vertex:
    def __init__(self, x, y, z):
        self.x = x
        self.y = y
        self.z = z
        self.free = True
        #self.directions = {'Ahead': True, 'Right': True, 'Back': True, 'Left': True}
        self.directions = {'Ahead': True, 'Left': True, 'Back': True, 'Right': True}
        self.index = 0

    def delete_ahead(self):
        self.directions['Ahead'] = False

    def delete_back(self):
        self.directions['Back'] = False

    def delete_left(self):
        self.directions['Left'] = False

    def delete_right(self):
        self.directions['Right'] = False

    def delete_direction(self, direction):
        self.directions[direction] = False

class Command:
    def __init__(self, angle=None, altitude=None, vertex=None):
        self.angle = angle
        self.altitude = altitude
        self.vertex = vertex

class angle:
    def __init__(self, angle):
        self.angle = angle

class altitude:
    def __init__(self, altitude):
        self.altitude = altitude

class PantoPlanning:
    def __init__(self, path_manager ,start_vertex, end_vertex):
        self.list_vertex_path=[]
        self.list_edge_path=[]
        self.list_vertexes = path_manager.vertexes
        self.start_vertex = start_vertex
        self.end_vertex = end_vertex
        self.path_manager = path_manager
        self.list_commands = []
        self.change_path = []
        self.change_path.append(False)


    def add_vertex_in_path(self, v):
        self.list_vertex_path.append(v)

    def delete_last_vertex_in_path(self):
        self.list_vertex_path.pop()

    def action(self, next, current_vertex, direction):
        if next is None or not next.free:
            #print(f"Dir Eliminata {current_vertex.x}, {current_vertex.z}, {current_vertex.index}, {direction}")
            current_vertex.delete_direction(direction)
            current_vertex.index = current_vertex.index + 1
            return True
        elif next.free:
            #print(f"Nuovo punto: {next.x}, {next.z}, {next.free}")
            current_vertex.delete_direction(direction)
            current_vertex.index = current_vertex.index + 1
            next.free = False
            self.list_vertex_path.append(next)
            return False

    def build_path(self):
        current_vertex = self.start_vertex
        self.list_vertex_path.append(current_vertex)
        while (self.list_vertex_path[-1].x != self.end_vertex.x or self.list_vertex_path[-1].z != self.end_vertex.z):
            current_vertex = self.list_vertex_path[-1]
            if(current_vertex.index < 4):
                #print(f"Current {current_vertex.x}, {current_vertex.z}, {current_vertex.directions}")
                for direction in list(current_vertex.directions.keys())[current_vertex.index:]:
                    if direction == "Ahead" and current_vertex.directions[direction]:
                        next = self.path_manager.increment_step_positive_x(current_vertex)
                        breaker = self.action(next, current_vertex, direction)
                        if not breaker:
                            break
                    elif direction == "Back" and current_vertex.directions[direction]:
                        next = self.path_manager.increment_step_negative_x(current_vertex)
                        breaker = self.action(next, current_vertex, direction)
                        if not breaker:
                            break
                    elif direction == "Left" and current_vertex.directions[direction]:
                        next = self.path_manager.increment_step_negative_z(current_vertex)
                        breaker = self.action(next, current_vertex, direction)
                        if not breaker:
                            break
                    elif direction == "Right" and current_vertex.directions[direction]:
                        next = self.path_manager.increment_step_positive_z(current_vertex)
                        breaker = self.action(next, current_vertex, direction)
                        if not breaker:
                            break
            else:
                #print(f"Punto eliminato { self.list_vertex_path[-1]}")
                self.delete_last_vertex_in_path()

    def check_vertexes(self):
        obstacles = get_obstacles_path_manager()
        for vertex in self.list_vertexes:
            vertex.free = True
            for obstacle in obstacles:
                if (vertex.x >= obstacle.min_x - 10 and vertex.x <= obstacle.max_x + 10 and
                        vertex.z >= obstacle.min_z - 10 and vertex.z <= obstacle.max_z + 10):
                    vertex.free = False
                    break


    def check_two_points(self, one, two, list_blocked_points):
        min_x = min(one.x, two.x)
        min_z = min(one.z, two.z)
        max_x = max(one.x, two.x)
        max_z = max(one.z, two.z)
        for point in list_blocked_points:
            if point.x >= min_x and point.x <= max_x and point.z >= min_z and point.z <= max_z:
                return True
        return False

    def delete_useless_points(self, list_blocked_points):
        lista_temp=[]
        lista_temp.append(self.start_vertex)
        lista_temp.append(self.end_vertex)
        prev_len = len(self.list_vertex_path)
        j = 0

        for i in range(0, len(self.list_vertex_path)):
            result = self.check_two_points(self.list_vertex_path[j], self.list_vertex_path[i], list_blocked_points)
            if result :
                #print(f"Punto Ostacolato {i}: {self.list_vertex_path[i]}")
                lista_temp.insert(-1, self.list_vertex_path[i - 1])
                j = i - 1

        self.list_edge_path = lista_temp

        #print(f"Prev_len: {prev_len-1}, actual_len: {len(self.list_edge_path)}")
        if len(self.list_edge_path) < prev_len-1:
            self.list_vertex_path = self.list_edge_path
            self.list_edge_path = []
            self.delete_useless_points(list_blocked_points)


    def free_path(self):
        for vertex in self.list_vertexes:
            if vertex in self.list_vertex_path:
                vertex.free = True
        self.check_vertexes()




    def smooth_path(self):
        print("INIZIO SMOOTH")
        list_blocked_points = []
        for vertex in self.list_vertexes:
            if not vertex.free:
                list_blocked_points.append(vertex)
        self.list_edge_path.append(self.start_vertex)
        self.list_edge_path.append(self.end_vertex)
        self.delete_useless_points(list_blocked_points)
        self.join_points()
        self.connect_farthest_visible()


    def join_points(self):
        new_path = []

        for i in range(len(self.list_vertex_path) - 1):
            a = self.list_vertex_path[i]
            b = self.list_vertex_path[i + 1]
            new_path.append(a)

            curr_x = a.x
            curr_z = a.z

            # Spostamento lungo X (sia positivo che negativo)
            step_x = 5 if b.x > curr_x else -5
            while curr_x != b.x:
                curr_x += step_x
                # Evitiamo di duplicare b se z è già uguale
                if curr_x != b.x or curr_z != b.z:
                    new_path.append(vertex(curr_x, 0, curr_z))

            # Spostamento lungo Z (sia positivo che negativo)
            step_z = 5 if b.z > curr_z else -5
            while curr_z != b.z:
                curr_z += step_z
                if curr_z != b.z:
                    new_path.append(vertex(curr_x, 0, curr_z))

        # Aggiungi l'ultimo punto del percorso
        if self.list_vertex_path:
            new_path.append(self.list_vertex_path[-1])

        self.list_vertex_path = new_path

    def connect_farthest_visible(self):
        if len(self.list_vertex_path) <= 2:
            return

        list_blocked_points = [v for v in self.list_vertexes if not v.free]
        new_path = [self.list_vertex_path[0]]
        current_idx = 0

        while current_idx < len(self.list_vertex_path) - 1:
            farthest_idx = current_idx + 1

            # Cerca partendo dalla fine verso current_idx + 1
            for check_idx in range(len(self.list_vertex_path) - 1, current_idx + 1, -1):
                if not self.check_two_points(self.list_vertex_path[current_idx], self.list_vertex_path[check_idx],
                                             list_blocked_points):
                    farthest_idx = check_idx
                    break

            new_path.append(self.list_vertex_path[farthest_idx])
            current_idx = farthest_idx

        self.list_vertex_path = new_path

    def add_rotation_angles_relative(self, initial_orientation):
        new_path = [altitude(15)]

        previous_angle = initial_orientation

        for i in range(len(self.list_vertex_path) - 1):
            current = self.list_vertex_path[i]
            next_vertex = self.list_vertex_path[i + 1]

            dx = next_vertex.x - current.x
            dz = next_vertex.z - current.z

            current_angle = math.degrees(math.atan2(dz, dx))

            rotation = current_angle - previous_angle

            # Normalizzazione tra -180 e +180 gradi
            rotation = (rotation + 180) % 360 - 180

            new_path.append(angle(rotation))
            new_path.append(next_vertex)

            previous_angle = current_angle

        self.list_commands = new_path

    def add_rotation_angles(self, initial_orientation=0.0):
        v = vertex(x=0, y=15.0, z=0)
        new_path = [Command(vertex = v, altitude=15.0)]

        for i in range(len(self.list_vertex_path) - 1):
            current = self.list_vertex_path[i]
            next_vertex = self.list_vertex_path[i + 1]

            dx = next_vertex.x - current.x
            dz = next_vertex.z - current.z

            target_angle = math.degrees(math.atan2(dx, -dz))
            target_angle = (target_angle + 180) % 360 - 180

            new_path.append(
                Command(
                    angle=target_angle,
                    vertex=next_vertex
                )
            )

        self.list_commands = new_path

    def cylinder_found(self, cylinder, margin=7.0):

        cx, cz = cylinder["center_xz"]
        radius = float(cylinder["radius"])

        found = False
        previous_vertex = None

        self.colliding_vertex_indices = set()

        for command in self.list_commands:

            if command.vertex is None:
                continue

            current_vertex = command.vertex

            # Recupero indice del vertice nel path originale
            vertex_index = next(
                (i for i, v in enumerate(self.list_vertex_path)
                 if v is current_vertex),
                None
            )

            # Controllo vertice
            dx = cx - current_vertex.x
            dz = cz - current_vertex.z

            if dx ** 2 + dz ** 2 <= radius ** 2:
                print(f"Sovrapposizione con vertice: {vertex_index}")
                found = True

                if vertex_index is not None:
                    self.colliding_vertex_indices.add(vertex_index)

            if previous_vertex is not None:

                A = previous_vertex
                B = current_vertex

                theta = math.radians(command.angle)

                nx = math.cos(theta)
                nz = math.sin(theta)

                P1 = (A.x + margin * nx, A.z + margin * nz)
                P2 = (A.x - margin * nx, A.z - margin * nz)
                P3 = (B.x - margin * nx, B.z - margin * nz)
                P4 = (B.x + margin * nx, B.z + margin * nz)

                ux = math.sin(theta)
                uz = -math.cos(theta)

                dx = cx - A.x
                dz = cz - A.z

                longitudinal = dx * ux + dz * uz
                lateral = dx * nx + dz * nz

                length = math.sqrt(
                    (B.x - A.x) ** 2 + (B.z - A.z) ** 2
                )

                inside = (
                        0 <= longitudinal <= length
                        and -margin <= lateral <= margin
                )

                collision = inside

                if not inside:
                    corners = [P1, P2, P3, P4]

                    for i in range(4):
                        x1, z1 = corners[i]
                        x2, z2 = corners[(i + 1) % 4]

                        sx = x2 - x1
                        sz = z2 - z1

                        denominator = sx * sx + sz * sz

                        if denominator == 0:
                            continue

                        t = ((cx - x1) * sx + (cz - z1) * sz) / denominator
                        t = max(0.0, min(1.0, t))

                        px = x1 + t * sx
                        pz = z1 + t * sz

                        if (cx - px) ** 2 + (cz - pz) ** 2 <= radius ** 2:
                            collision = True
                            break

                if collision:
                    print(f"CERCHIO INTERSECA IL SEGMENTO: {vertex_index}")
                    found = True

                    # Il segmento A-B viene identificato con l'indice
                    # del suo vertice finale B nel path originale.
                    if vertex_index is not None:
                        self.colliding_vertex_indices.add(vertex_index)

            previous_vertex = current_vertex

        self.colliding_vertex_indices = sorted(self.colliding_vertex_indices)

        print("Indici dei vertici coinvolti:", self.colliding_vertex_indices)

        return found

    def nearest_vertex(self, point):
        free_vertexes = [v for v in self.path_manager.vertexes if v.free]
        return min(
            free_vertexes,
            key=lambda v: (v.x - point.x) ** 2 + (v.z - point.z) ** 2
        )

    def dijkstra_2d(self, start: vertex, end: vertex):

        free_vertexes = [
            v for v in self.path_manager.vertexes if v.free
        ]

        # Indicizza i vertici liberi tramite le coordinate X-Z
        vertex_map = {
            (v.x, v.z): v
            for v in free_vertexes
        }

        start_key = (start.x, start.z)
        end_key = (end.x, end.z)

        if start_key not in vertex_map or end_key not in vertex_map:
            print("ERRORE: start o end non presenti tra i vertici liberi")
            print(f"Start: {start_key}, presente: {start_key in vertex_map}")
            print(f"End: {end_key}, presente: {end_key in vertex_map}")
            return []

        directions = [
            (-1, 0), (1, 0),
            (0, -1), (0, 1),
            (-1, -1), (-1, 1),
            (1, -1), (1, 1)
        ]

        distances = {start_key: 0.0}
        came_from = {start_key: None}

        queue = [(0.0, start_key)]

        while queue:

            current_dist, current_key = heapq.heappop(queue)

            if current_dist > distances[current_key]:
                continue

            if current_key == end_key:
                path = []
                while current_key is not None:
                    path.append(vertex_map[current_key])
                    current_key = came_from[current_key]

                path.reverse()
                return path

            current_x, current_z = current_key

            for dx, dz in directions:

                next_key = (
                    current_x + dx * self.path_manager.step,
                    current_z + dz * self.path_manager.step
                )

                neighbor = vertex_map.get(next_key)

                if neighbor is None:
                    continue

                cost = math.sqrt(
                    (neighbor.x - current_x) ** 2 +
                    (neighbor.z - current_z) ** 2
                )

                new_dist = current_dist + cost

                if new_dist < distances.get(next_key, float("inf")):
                    distances[next_key] = new_dist
                    came_from[next_key] = current_key

                    heapq.heappush(queue, (new_dist, next_key))

        print("Dijkstra: destinazione non raggiungibile")
        return []

    def simplify_path(self, path):

        if len(path) <= 2:
            return path

        simplified = [path[0]]

        for i in range(1, len(path) - 1):

            prev = path[i - 1]
            curr = path[i]
            next_v = path[i + 1]

            dx1 = curr.x - prev.x
            dz1 = curr.z - prev.z

            dx2 = next_v.x - curr.x
            dz2 = next_v.z - curr.z

            # Se cambia direzione, mantieni il punto
            if dx1 * dz2 != dz1 * dx2:
                simplified.append(curr)

        simplified.append(path[-1])

        return simplified

    def process_recalculating(self, index, pos):


        if not self.colliding_vertex_indices:
            print("Ricalcolo annullato: nessun vertice in collisione.")
            return

        max_index = max(self.colliding_vertex_indices)

        current_vertex = vertex(x=pos[0], y=pos[1], z=pos[2])
        target_vertex = self.list_vertex_path[max_index]
        print(f"Target vertex: x={target_vertex.x}, z={target_vertex.z}")
        current_vertex= self.nearest_vertex(current_vertex)
        print(f"Current vertex: x={current_vertex.x}, z={current_vertex.z}")
        new_path = self.dijkstra_2d(current_vertex, target_vertex)
        new_path = self.simplify_path(new_path)

        print(f"Index = {index}")
        # Sostituisce i vertici da index a max_index - 1
        self.list_vertex_path[index:max_index] = new_path
        self.smooth_path()
        self.add_rotation_angles()
        self.change_path[0]=True
        print("\n========== RICALCOLO PERCORSO ==========")

        print(f"Lunghezza new_path (Dijkstra): {len(new_path)}")
        print("Punti calcolati da Dijkstra:")
        for i, v in enumerate(new_path):
            print(f"  [{i}] x={v.x}, y={v.y}, z={v.z}")

        print(f"\nLunghezza nuovo list_vertex_path: {len(self.list_vertex_path)}")
        print("Nuovi punti del percorso:")
        for i, v in enumerate(self.list_vertex_path):
            print(f"  [{i}] x={v.x}, y={v.y}, z={v.z}")

        print("========================================\n")


    def run(self):
        self.build_path()
        self.free_path()
        self.smooth_path()
        self.add_rotation_angles(0.0)
        for i in self.list_commands:
            if i.angle!=None:
                print(f"Rotazione: {i.angle}°")

            if i.altitude!=None:
                print(f"Altitudine: {i.altitude} m")

            if i.vertex!=None:
                print(f"Punto: {i.vertex.x}, {i.vertex.y}, {i.vertex.z}")







