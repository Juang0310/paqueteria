import random
import requests
from ortools.constraint_solver import pywrapcp, routing_enums_pb2
import math

class Ubicacion:
    def __init__(self, id, latitud, longitud, demanda=1):
        self.id = id
        self.latitud = latitud
        self.longitud = longitud
        self.demanda = demanda

class CentroDistribucion(Ubicacion):
    def __init__(self, latitud, longitud):
        super().__init__(0, latitud, longitud, demanda=0)

class Furgoneta:
    def __init__(self, id, capacidad=40):
        self.id = id
        self.capacidad = capacidad

class PlanificadorRutas:
    def __init__(self, num_paquetes=200, num_furgonetas=5):
        self.num_paquetes = num_paquetes
        self.num_furgonetas = num_furgonetas
        self.deposito = CentroDistribucion(4.710989, -74.072090)  # Bogotá
        self.furgonetas = [Furgoneta(i) for i in range(num_furgonetas)]
        self.ubicaciones = self._generar_ubicaciones()
        self.matriz_tiempo, self.matriz_distancia = self._obtener_matriz()

    def _generar_ubicaciones(self):
        ubicaciones = [self.deposito]
        paquetes_restantes = self.num_paquetes
        id_cliente = 1
        while paquetes_restantes > 0:
            latitud = 4.5 + random.uniform(-0.5, 0.5)
            longitud = -74.1 + random.uniform(-0.5, 0.5)
            demanda = random.randint(1, 5)
            if demanda > paquetes_restantes:
                demanda = paquetes_restantes
            paquetes_restantes -= demanda
            ubicaciones.append(Ubicacion(id_cliente, latitud, longitud, demanda))
            id_cliente += 1
        print(f"Se generaron {len(ubicaciones)-1} direcciones para {self.num_paquetes} paquetes.")
        return ubicaciones

    def _obtener_matriz(self):
        if len(self.ubicaciones) <= 50:
            try:
                return self._obtener_matriz_ors()
            except Exception as e:
                print(f"Error en ORS: {e}, usando matriz sintética Haversine.")
        return self._matriz_sintetica()

    def _obtener_matriz_ors(self):
        api_key = "TU_API_KEY_DE_ORS"  # Reemplaza con tu clave gratuita
        url = "https://api.openrouteservice.org/v2/matrix/driving-car"
        coordenadas = [[u.longitud, u.latitud] for u in self.ubicaciones]
        body = {"locations": coordenadas, "metrics": ["distance", "duration"]}
        headers = {"Authorization": api_key, "Content-Type": "application/json"}

        print("🛰️ Consultando matriz ORS...")
        respuesta = requests.post(url, json=body, headers=headers)
        datos = respuesta.json()

        if "distances" not in datos or "durations" not in datos:
            raise ValueError("No se recibieron 'distances' o 'durations' de la API")

        distancias_km = [[round(x / 1000, 2) for x in fila] for fila in datos["distances"]]
        tiempos_s = datos["durations"]
        return tiempos_s, distancias_km

    def _matriz_sintetica(self):
        n = len(self.ubicaciones)
        matriz_tiempo = [[0]*n for _ in range(n)]
        matriz_distancia = [[0]*n for _ in range(n)]

        for i in range(n):
            for j in range(n):
                if i == j:
                    continue
                lat1, lon1, lat2, lon2 = map(math.radians,
                                             [self.ubicaciones[i].latitud,
                                              self.ubicaciones[i].longitud,
                                              self.ubicaciones[j].latitud,
                                              self.ubicaciones[j].longitud])
                dlat, dlon = lat2 - lat1, lon2 - lon1
                a = math.sin(dlat/2)**2 + math.cos(lat1)*math.cos(lat2)*math.sin(dlon/2)**2
                distancia = 2 * 6371 * math.asin(math.sqrt(a))  # km
                matriz_distancia[i][j] = round(distancia, 2)
                matriz_tiempo[i][j] = int(distancia / 40 * 60 * 60)  # segundos, 40km/h
        return matriz_tiempo, matriz_distancia

    def resolver(self):
        n = len(self.ubicaciones)
        deposito = 0
        manager = pywrapcp.RoutingIndexManager(n, self.num_furgonetas, deposito)
        routing = pywrapcp.RoutingModel(manager)

        def callback_tiempo(desde_index, hasta_index):
            desde, hasta = manager.IndexToNode(desde_index), manager.IndexToNode(hasta_index)
            return int(self.matriz_tiempo[desde][hasta])
        routing.SetArcCostEvaluatorOfAllVehicles(routing.RegisterTransitCallback(callback_tiempo))

        demandas = [u.demanda for u in self.ubicaciones]
        def callback_demanda(index):
            return demandas[manager.IndexToNode(index)]
        routing.AddDimensionWithVehicleCapacity(routing.RegisterUnaryTransitCallback(callback_demanda), 0,
                                                [v.capacidad for v in self.furgonetas],
                                                True, "Capacidad")

        routing.AddDimension(routing.RegisterTransitCallback(callback_tiempo), 30*60, 8*60*60, False, "Tiempo")

        parametros_busqueda = pywrapcp.DefaultRoutingSearchParameters()
        parametros_busqueda.first_solution_strategy = routing_enums_pb2.FirstSolutionStrategy.PATH_CHEAPEST_ARC
        parametros_busqueda.local_search_metaheuristic = routing_enums_pb2.LocalSearchMetaheuristic.GUIDED_LOCAL_SEARCH
        parametros_busqueda.time_limit.seconds = 300

        print("Resolviendo rutas...")
        solucion = routing.SolveWithParameters(parametros_busqueda)
        if solucion:
            self._mostrar_resultados(manager, routing, solucion)
        else:
            print("No se encontró solución. Relaja restricciones o aumenta time_limit.")

    def _mostrar_resultados(self, manager, routing, solucion):
        total_km = 0
        total_paquetes = 0

        for id_furgoneta in range(self.num_furgonetas):
            index = routing.Start(id_furgoneta)
            ruta_km = 0
            paquetes_entregados = 0
            ruta_ids = []
            while not routing.IsEnd(index):
                nodo = manager.IndexToNode(index)
                ruta_ids.append(nodo)
                paquetes_entregados += self.ubicaciones[nodo].demanda
                next_index = solucion.Value(routing.NextVar(index))
                if not routing.IsEnd(next_index):
                    ruta_km += self.matriz_distancia[nodo][manager.IndexToNode(next_index)]
                index = next_index
            print(f"Furgoneta {id_furgoneta+1}:")
            print(f"  Ruta: {ruta_ids}")
            print(f"  Paquetes entregados: {paquetes_entregados}")
            print(f"  Distancia recorrida: {ruta_km:.2f} km")
            total_km += ruta_km
            total_paquetes += paquetes_entregados

        print(f"Total de paquetes enviados: {total_paquetes}")
        print(f"Distancia total recorrida: {total_km:.2f} km")

if __name__ == "__main__":
    planificador = PlanificadorRutas(num_paquetes=200, num_furgonetas=5)
    planificador.resolver()
