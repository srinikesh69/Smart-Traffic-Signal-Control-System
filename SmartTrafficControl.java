package srinikesh;


class TrafficSegmentTree {
    private int[] tree;
    private int[] maxTree; // To track maximum congestion
    private int n;

    public TrafficSegmentTree(int[] initialTraffic) {
        this.n = initialTraffic.length;
        this.tree = new int[4 * n];
        this.maxTree = new int[4 * n];
        build(initialTraffic, 0, 0, n - 1);
    }

    private void build(int[] arr, int node, int start, int end) {
        if (start == end) {
            tree[node] = arr[start];
            maxTree[node] = arr[start];
            return;
        }
        int mid = start + (end - start) / 2;
        build(arr, 2 * node + 1, start, mid);
        build(arr, 2 * node + 2, mid + 1, end);
        tree[node] = tree[2 * node + 1] + tree[2 * node + 2];
        maxTree[node] = (maxTree[2 * node + 1] > maxTree[2 * node + 2]) ? maxTree[2 * node + 1] : maxTree[2 * node + 2];
    }

    public void update(int index, int newValue) {
        update(0, 0, n - 1, index, newValue);
    }

    private void update(int node, int start, int end, int index, int newValue) {
        if (start == end) {
            tree[node] = newValue;
            maxTree[node] = newValue;
            return;
        }
        int mid = start + (end - start) / 2;
        if (index <= mid) {
            update(2 * node + 1, start, mid, index, newValue);
        } else {
            update(2 * node + 2, mid + 1, end, index, newValue);
        }
        tree[node] = tree[2 * node + 1] + tree[2 * node + 2];
        maxTree[node] = (maxTree[2 * node + 1] > maxTree[2 * node + 2]) ? maxTree[2 * node + 1] : maxTree[2 * node + 2];
    }

    public int queryTotalTraffic(int L, int R) {
        return querySum(0, 0, n - 1, L, R);
    }

    private int querySum(int node, int start, int end, int L, int R) {
        if (R < start || end < L) return 0;
        if (L <= start && end <= R) return tree[node];
        int mid = start + (end - start) / 2;
        return querySum(2 * node + 1, start, mid, L, R) + querySum(2 * node + 2, mid + 1, end, L, R);
    }

    public int queryMaxCongestion(int L, int R) {
        return queryMax(0, 0, n - 1, L, R);
    }

    private int queryMax(int node, int start, int end, int L, int R) {
        if (R < start || end < L) return -1; // Assuming traffic is never negative
        if (L <= start && end <= R) return maxTree[node];
        int mid = start + (end - start) / 2;
        int leftMax = queryMax(2 * node + 1, start, mid, L, R);
        int rightMax = queryMax(2 * node + 2, mid + 1, end, L, R);
        return (leftMax > rightMax) ? leftMax : rightMax;
    }
}

// ==========================================
// 2. FENWICK TREE / BIT (Prefix Traffic Calculation)
// ==========================================
class TrafficFenwickTree {
    private int[] bit;
    private int n;

    public TrafficFenwickTree(int[] initialTraffic) {
        this.n = initialTraffic.length;
        this.bit = new int[n + 1];
        for (int i = 0; i < n; i++) {
            update(i, initialTraffic[i]);
        }
    }

    public void update(int index, int delta) {
        int idx = index + 1; 
        while (idx <= n) {
            bit[idx] += delta;
            idx += idx & (-idx);
        }
    }

    public int queryPrefixSum(int index) {
        int sum = 0;
        int idx = index + 1;
        while (idx > 0) {
            sum += bit[idx];
            idx -= idx & (-idx);
        }
        return sum;
    }
}

// ==========================================
// 3. GRAPH ALGORITHMS (Road Network & Custom Structures)
// ==========================================
class RoadNetwork {
    // Custom Linked List Nodes for Adjacency List
    static class EdgeNode {
        int dest;
        int travelTime;
        boolean isBlocked;
        EdgeNode next;

        EdgeNode(int dest, int travelTime) {
            this.dest = dest;
            this.travelTime = travelTime;
            this.isBlocked = false;
            this.next = null;
        }
    }

    private int vertices;
    private EdgeNode[] adjList; // Head array of our custom linked list

    public RoadNetwork(int vertices) {
        this.vertices = vertices;
        this.adjList = new EdgeNode[vertices];
    }

    public void addRoad(int source, int dest, int travelTime) {
        EdgeNode newNode = new EdgeNode(dest, travelTime);
        newNode.next = adjList[source];
        adjList[source] = newNode;
    }

    public void setRoadStatus(int source, int dest, boolean isBlocked) {
        EdgeNode current = adjList[source];
        while (current != null) {
            if (current.dest == dest) {
                current.isBlocked = isBlocked;
                break;
            }
            current = current.next;
        }
    }

    // Dijkstra's Algorithm using a basic array instead of built-in PriorityQueue
    public void printShortestRoute(int start, int end) {
        int[] distances = new int[vertices];
        int[] parent = new int[vertices];
        boolean[] visited = new boolean[vertices];

        for (int i = 0; i < vertices; i++) {
            distances[i] = Integer.MAX_VALUE;
            parent[i] = -1;
        }
        
        distances[start] = 0;

        for (int count = 0; count < vertices - 1; count++) {
            // Find minimum distance vertex from the set of unvisited vertices
            int u = -1;
            int minDistance = Integer.MAX_VALUE;
            for (int i = 0; i < vertices; i++) {
                if (!visited[i] && distances[i] < minDistance) {
                    minDistance = distances[i];
                    u = i;
                }
            }

            if (u == -1) break; // Rest of nodes unreachable
            visited[u] = true;

            // Traverse edges of u
            EdgeNode current = adjList[u];
            while (current != null) {
                if (!current.isBlocked && !visited[current.dest]) {
                    int v = current.dest;
                    int newDist = distances[u] + current.travelTime;
                    if (newDist < distances[v]) {
                        distances[v] = newDist;
                        parent[v] = u;
                    }
                }
                current = current.next;
            }
        }

        // Custom Path reconstruction using fixed array
        if (distances[end] == Integer.MAX_VALUE) {
            System.out.println("No open route found to target!");
            return;
        }

        int[] path = new int[vertices];
        int pathCount = 0;
        for (int at = end; at != -1; at = parent[at]) {
            path[pathCount++] = at;
        }

        System.out.print("Optimal Route: ");
        for (int i = pathCount - 1; i >= 0; i--) {
            System.out.print(path[i] + (i > 0 ? " -> " : ""));
        }
        System.out.println(" (Total Travel Time: " + distances[end] + " mins)");
    }

    // Custom Queue-less BFS via a plain fixed array acting as a basic Queue
    public boolean isRouteConnected(int start, int end) {
        boolean[] visited = new boolean[vertices];
        int[] queue = new int[vertices];
        int front = 0;
        int rear = 0;

        visited[start] = true;
        queue[rear++] = start;

        while (front < rear) {
            int current = queue[front++];
            if (current == end) return true;

            EdgeNode edge = adjList[current];
            while (edge != null) {
                if (!visited[edge.dest] && !edge.isBlocked) {
                    visited[edge.dest] = true;
                    queue[rear++] = edge.dest;
                }
                edge = edge.next;
            }
        }
        return false;
    }
}

// ==========================================
// 4. GREEDY METHODS (Dynamic Green Light Allocation)
// ==========================================
class TrafficLightScheduler {
    static class Lane {
        int laneId;
        int vehicleCount;
        int waitingTime;

        Lane(int laneId, int vehicleCount, int waitingTime) {
            this.laneId = laneId;
            this.vehicleCount = vehicleCount;
            this.waitingTime = waitingTime;
        }

        double calculatePriorityWeight() {
            return (vehicleCount * 0.7) + (waitingTime * 0.3);
        }
    }

    public static void scheduleGreenLights(Lane[] lanes) {
        // Bubble Sort implementation to avoid built-in collection sorts
        int n = lanes.length;
        for (int i = 0; i < n - 1; i++) {
            for (int j = 0; j < n - i - 1; j++) {
                if (lanes[j].calculatePriorityWeight() < lanes[j + 1].calculatePriorityWeight()) {
                    // Swap lanes[j] and lanes[j+1]
                    Lane temp = lanes[j];
                    lanes[j] = lanes[j + 1];
                    lanes[j + 1] = temp;
                }
            }
        }

        System.out.println("\n--- Greedy Traffic Signal Schedule ---");
        for (int i = 0; i < lanes.length; i++) {
            Lane lane = lanes[i];
            int allocatedTime = (lane.vehicleCount * 2);
            if (allocatedTime > 60) allocatedTime = 60;
            if (allocatedTime < 15) allocatedTime = 15;
            
            System.out.printf("Priority %d -> Lane %d | Vehicles: %d | Wait: %ds | Allocated Green: %ds\n", 
                    (i + 1), lane.laneId, lane.vehicleCount, lane.waitingTime, allocatedTime);
        }
    }
}

// ==========================================
// 5. DYNAMIC PROGRAMMING (Grid Speed Optimization)
// ==========================================
class GridSpeedOptimizer {
    public static int optimizeCorridorSpeed(int[][] speedPenaltyGrid) {
        int intersections = speedPenaltyGrid.length;
        int speedChoices = speedPenaltyGrid[0].length;
        
        int[][] dp = new int[intersections][speedChoices];
        
        for (int j = 0; j < speedChoices; j++) {
            dp[0][j] = speedPenaltyGrid[0][j];
        }

        for (int i = 1; i < intersections; i++) {
            for (int j = 0; j < speedChoices; j++) {
                int minPreviousCost = Integer.MAX_VALUE;
                for (int k = 0; k < speedChoices; k++) {
                    int diff = j - k;
                    if (diff < 0) diff = -diff; // Manual absolute value calculation
                    int shiftPenalty = diff * 5; 
                    
                    int totalPrev = dp[i - 1][k] + shiftPenalty;
                    if (totalPrev < minPreviousCost) {
                        minPreviousCost = totalPrev;
                    }
                }
                dp[i][j] = speedPenaltyGrid[i][j] + minPreviousCost;
            }
        }

        int minTotalPenalty = Integer.MAX_VALUE;
        for (int j = 0; j < speedChoices; j++) {
            if (dp[intersections - 1][j] < minTotalPenalty) {
                minTotalPenalty = dp[intersections - 1][j];
            }
        }

        return minTotalPenalty;
    }
}

public class SmartTrafficControl {
    public static void main(String[] args) {
        System.out.println("====== SMART TRAFFIC SIGNAL CONTROL SYSTEM ======");

        // 1. Segment Tree Demo (Traffic Density)
        System.out.println("\n>> [1/5] Initializing Segment Tree for Signals 0 to 3...");
        int[] roadTraffic = {20, 15, 35, 10}; 
        TrafficSegmentTree segTree = new TrafficSegmentTree(roadTraffic);
        System.out.println("Total traffic (Signals 0-2): " + segTree.queryTotalTraffic(0, 2) + " vehicles");
        System.out.println("Max congestion (Signals 0-3): " + segTree.queryMaxCongestion(0, 3) + " vehicles");
        
        System.out.println("-> Live update: Road A (index 0) congestion jumps to 50 vehicles.");
        segTree.update(0, 50);
        System.out.println("New Max congestion (Signals 0-3): " + segTree.queryMaxCongestion(0, 3) + " vehicles");

        // 2. Fenwick Tree Demo (Prefix Counting)
        System.out.println("\n>> [2/5] Initializing Fenwick Tree for Traffic Trends...");
        int[] trafficStream = {10, 20, 15, 25, 30};
        TrafficFenwickTree bitTree = new TrafficFenwickTree(trafficStream);
        System.out.println("Cumulative traffic up to Signal 2: " + bitTree.queryPrefixSum(2) + " vehicles");
        
        System.out.println("-> Live update: 10 more vehicles pass through Signal 1.");
        bitTree.update(1, 10); 
        System.out.println("New cumulative traffic up to Signal 2: " + bitTree.queryPrefixSum(2) + " vehicles");

        // 3. Graph Algorithms Demo (Emergency Routing)
        System.out.println("\n>> [3/5] Setting up Road Network Graph...");
        RoadNetwork cityMap = new RoadNetwork(5);
        cityMap.addRoad(0, 1, 5);  
        cityMap.addRoad(1, 2, 3);  
        cityMap.addRoad(2, 4, 2);  
        cityMap.addRoad(0, 3, 2);  
        cityMap.addRoad(3, 4, 10); 

        System.out.println("Emergency! Routing Ambulance from Junction 0 to Hospital (4)...");
        cityMap.printShortestRoute(0, 4);

        System.out.println("-> Accident Warning: Road B to C (1 -> 2) is completely BLOCKED!");
        cityMap.setRoadStatus(1, 2, true);
        System.out.println("Is Route (0 -> 4) still connected? " + cityMap.isRouteConnected(0, 4));
        cityMap.printShortestRoute(0, 4);

        // 4. Greedy Method Demo (Dynamic Green Lights)
        System.out.println("\n>> [4/5] Executing Greedy Lane Scheduling...");
        TrafficLightScheduler.Lane[] intersectionLanes = new TrafficLightScheduler.Lane[3];
        intersectionLanes[0] = new TrafficLightScheduler.Lane(1, 45, 120); 
        intersectionLanes[1] = new TrafficLightScheduler.Lane(2, 10, 30);  
        intersectionLanes[2] = new TrafficLightScheduler.Lane(3, 35, 40);  
        TrafficLightScheduler.scheduleGreenLights(intersectionLanes);

        // 5. Dynamic Programming Demo (Corridor Optimization)
        System.out.println("\n>> [5/5] Calculating Optimal Grid Coordination...");
        int[][] speedPenaltyMatrix = {
            {10, 20, 5},   
            {15, 5, 30},   
            {5, 25, 20}    
        };
        int minDelayCost = GridSpeedOptimizer.optimizeCorridorSpeed(speedPenaltyMatrix);
        System.out.println("Minimum operational delay score for corridor: " + minDelayCost);
    }
}