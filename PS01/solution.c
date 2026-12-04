
#include <stdio.h>
#include <math.h>

#define MAX 20
#define INF 999999

int main() {
    int n, m;
    int graph[MAX][MAX] = {0};

    float x[MAX], y[MAX];
    float g[MAX], h[MAX], f[MAX];
    float scale = INF;

    int open[MAX] = {0};
    int closed[MAX] = {0};
    int parent[MAX];

    int start, goal, current;
    int i, j, u, v, weight;
    int found = 0, iteration = 1;

    printf("\n====================================\n");
    printf("      AMBULANCE ROUTING SYSTEM\n");
    printf("          A* SEARCH\n");
    printf("====================================\n");

    /* Input number of nodes */
    printf("\nEnter number of locations (maximum %d): ", MAX);
    if (scanf("%d", &n) != 1 || n < 1 || n > MAX) {
        printf("Invalid number of locations!\n");
        return 0;
    }

    /* Input GPS coordinates */
    printf("\nEnter GPS coordinates of each location:\n");

    for (i = 0; i < n; i++) {
        printf("Node %d (X Y): ", i);

        if (scanf("%f %f", &x[i], &y[i]) != 2) {
            printf("Invalid coordinates!\n");
            return 0;
        }
    }

    /* Input number of roads */
    printf("\nEnter number of roads (maximum %d): ", n * (n - 1) / 2);

    if (scanf("%d", &m) != 1 ||
        m < 0 || m > n * (n - 1) / 2) {
        printf("Invalid number of roads!\n");
        return 0;
    }

    /* Input weighted undirected roads */
    printf("\nEnter roads as: source destination travel_time\n");
    printf("Node numbers range from 0 to %d.\n", n - 1);

    for (i = 0; i < m; i++) {
        printf("Road %d: ", i + 1);

        if (scanf("%d %d %d", &u, &v, &weight) != 3) {
            printf("Invalid road input!\n");
            return 0;
        }

        if (u < 0 || u >= n || v < 0 || v >= n ||
            u == v || weight <= 0 || graph[u][v] != 0) {
            printf("Invalid or duplicate road!\n");
            return 0;
        }

        graph[u][v] = graph[v][u] = weight;
    }

    /* Input start and goal */
    printf("\nEnter ambulance starting node: ");

    if (scanf("%d", &start) != 1) {
        printf("Invalid input!\n");
        return 0;
    }

    printf("Enter accident destination node: ");

    if (scanf("%d", &goal) != 1) {
        printf("Invalid input!\n");
        return 0;
    }

    if (start < 0 || start >= n || goal < 0 || goal >= n) {
        printf("Invalid start or goal node!\n");
        return 0;
    }

    if (start == goal) {
        printf("\nAmbulance is already at the destination.\n");
        printf("Travel time: 0 minutes\n");
        return 0;
    }

    /* Calculate admissible heuristic scale */
    for (i = 0; i < n; i++) {
        for (j = 0; j < n; j++) {
            if (graph[i][j] > 0) {
                float d = sqrt(
                    pow(x[i] - x[j], 2) +
                    pow(y[i] - y[j], 2)
                );

                if (d > 0 && graph[i][j] / d < scale) {
                    scale = graph[i][j] / d;
                }
            }
        }
    }

    if (scale == INF) {
        scale = 0;
    }

    /* Initialize A* values */
    for (i = 0; i < n; i++) {
        g[i] = f[i] = INF;

        h[i] = scale * sqrt(
            pow(x[i] - x[goal], 2) +
            pow(y[i] - y[goal], 2)
        );

        parent[i] = -1;
    }

    g[start] = 0;
    f[start] = h[start];
    open[start] = 1;

    printf("\n====================================\n");
    printf("           A* SEARCH STARTED\n");
    printf("====================================\n");

    /* A* algorithm */
    while (1) {
        current = -1;

        /* Find minimum f value in OPEN */
        for (i = 0; i < n; i++) {
            if (open[i] &&
                (current == -1 || f[i] < f[current])) {
                current = i;
            }
        }

        if (current == -1) {
            break;
        }

        open[current] = 0;
        closed[current] = 1;

        if (current == goal) {
            found = 1;
        }
        else {
            /* Explore neighbours */
            for (i = 0; i < n; i++) {
                if (graph[current][i] > 0) {
                    float newG = g[current] + graph[current][i];

                    if (newG < g[i]) {
                        g[i] = newG;
                        f[i] = g[i] + h[i];

                        parent[i] = current;

                        open[i] = 1;
                        closed[i] = 0;
                    }
                }
            }
        }

        /* Display each iteration */
        printf("\n------------------------------\n");
        printf("ITERATION %d\n", iteration++);
        printf("Selected Node: %d\n", current);

        printf("OPEN LIST: ");

        for (i = 0; i < n; i++) {
            if (open[i]) {
                printf("%d(g=%.1f,h=%.1f,f=%.1f) ",
                       i, g[i], h[i], f[i]);
            }
        }

        printf("\nCLOSED LIST: ");

        for (i = 0; i < n; i++) {
            if (closed[i]) {
                printf("%d ", i);
            }
        }

        printf("\n");

        if (found) {
            break;
        }
    }

    /* Display final route */
    printf("\n====================================\n");
    printf("             FINAL RESULT\n");
    printf("====================================\n");

    if (found) {
        int path[MAX], count = 0, temp = goal;

        while (temp != -1 && count < MAX) {
            path[count++] = temp;
            temp = parent[temp];
        }

        printf("\nShortest Path: ");

        for (i = count - 1; i >= 0; i--) {
            printf("%d", path[i]);

            if (i > 0) {
                printf(" -> ");
            }
        }

        printf("\nTotal Travel Time: %.2f minutes\n", g[goal]);
        printf("\nDestination reached successfully!\n");
    }
    else {
        printf("\nNo path exists between the selected locations.\n");
    }

    return 0;
}
