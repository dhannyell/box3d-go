// Command compare measures the port and the Box3D reference on the same scenes.
// It takes turns between them, so that a slow moment of the computer affects
// both, and stops when the final checksums differ. It prints Markdown tables.
//
// tools/cbench/README.md tells how to build the reference program:
//
//	go run ./cmd/compare -reference ../build/cbench
package main

import (
	"flag"
	"fmt"
	"log"
	"math"
	"os"
	"os/exec"
	"runtime"
	"strconv"
	"strings"
	"time"

	b3 "github.com/dhannyell/box3d-go"
	"github.com/dhannyell/box3d-go/samples"
)

type result struct {
	milliseconds float64
	checksum     uint64
	bodies       int
}

// pair holds the fastest run of each side.
type pair struct{ reference, port float64 }

func main() {
	log.SetFlags(0)
	reference := flag.String("reference", "", "path of the cbench program")
	workerList := flag.String("workers", "1,2,4,8", "worker counts")
	runs := flag.Int("runs", 4, "runs of each side; the fastest counts")
	sceneList := flag.String("scenes", "", "scene names; empty runs all")
	maxSteps := flag.Int("steps", 0, "largest number of steps; 0 runs all")
	flag.Parse()
	if *reference == "" || *runs < 1 {
		flag.Usage()
		os.Exit(2)
	}

	workers := parseWorkers(*workerList)
	var names []string
	results := map[string][]pair{}
	for _, scene := range samples.CompareScenes {
		if *sceneList != "" && !contains(*sceneList, scene.Name) {
			continue
		}
		if *maxSteps > 0 {
			scene.Steps = min(scene.Steps, *maxSteps)
		}
		names = append(names, scene.Name)
		for _, count := range workers {
			best := pair{math.Inf(1), math.Inf(1)}
			for range *runs {
				c, port := runReference(*reference, scene, count), runPort(scene, count)
				if c.checksum != port.checksum || c.bodies != port.bodies {
					log.Fatalf("%s with %s: the reference ends with %016x and %d bodies, the port with %016x and %d",
						scene.Name, plural(count), c.checksum, c.bodies, port.checksum, port.bodies)
				}
				best.reference = min(best.reference, c.milliseconds)
				best.port = min(best.port, port.milliseconds)
			}
			results[scene.Name] = append(results[scene.Name], best)
			fmt.Fprintf(os.Stderr, "%s, %s: reference %.0f ms, port %.0f ms\n", scene.Name, plural(count), best.reference, best.port)
		}
	}
	if len(names) == 0 {
		log.Fatalf("no scene has the name %q", *sceneList)
	}
	printScenes(names, workers, results)
	printScaling(names, workers, results)
}

func parseWorkers(list string) []int {
	var workers []int
	for field := range strings.SplitSeq(list, ",") {
		count, err := strconv.Atoi(field)
		if err != nil || count < 1 || count > b3.MaxWorkers {
			log.Fatalf("%q is not a number of workers from 1 to %d", field, b3.MaxWorkers)
		}
		workers = append(workers, count)
	}
	return workers
}

func contains(list, name string) bool {
	for field := range strings.SplitSeq(list, ",") {
		if field == name {
			return true
		}
	}
	return false
}

func runReference(path string, scene samples.CompareScene, workers int) result {
	out, err := exec.Command(path, scene.Name, strconv.Itoa(workers), strconv.Itoa(scene.Steps)).Output()
	if err != nil {
		log.Fatalf("reference: %v", err)
	}
	var r result
	var simdWidth int
	if _, err := fmt.Sscanf(string(out), "%f %x %d %d", &r.milliseconds, &r.checksum, &r.bodies, &simdWidth); err != nil {
		log.Fatalf("reference: cannot read %q: %v", out, err)
	}
	return r
}

// runPort starts the clock after the first step, as the reference does. The
// first step makes all the contacts.
func runPort(scene samples.CompareScene, workers int) result {
	def := b3.DefaultWorldDef()
	def.WorkerCount = workers
	def.Capacity = scene.Capacity
	world := b3.CreateWorld(&def)
	defer b3.DestroyWorld(world)
	beforeStep := scene.Build(world)
	runtime.GC()

	var start time.Time
	for i := range scene.Steps {
		if beforeStep != nil {
			beforeStep(i)
		}
		world.Step(1.0/60, 4)
		if i == 0 {
			start = time.Now()
		}
	}
	elapsed := time.Since(start)
	return result{
		milliseconds: float64(elapsed) / float64(time.Millisecond),
		checksum:     b3.Checksum(world),
		bodies:       world.GetCounters().BodyCount,
	}
}

// printScenes shows the times of each scene with the fewest and with the most
// workers.
func printScenes(names []string, workers []int, results map[string][]pair) {
	fmt.Print("| Scene |")
	columns := []int{0}
	if len(workers) > 1 {
		columns = append(columns, len(workers)-1)
	}
	for _, i := range columns {
		fmt.Printf(" Reference, %[1]s | Port, %[1]s | Port over reference |", plural(workers[i]))
	}
	fmt.Println("\n|---|" + strings.Repeat("---:|", 3*len(columns)))
	for _, name := range names {
		fmt.Printf("| `%s` |", name)
		for _, i := range columns {
			p := results[name][i]
			fmt.Printf(" %.0f ms | %.0f ms | %.2fx |", p.reference, p.port, p.port/p.reference)
		}
		fmt.Println()
	}
	fmt.Println()
}

func plural(workers int) string {
	if workers == 1 {
		return "1 worker"
	}
	return fmt.Sprintf("%d workers", workers)
}

// printScaling shows the geometric means over the scenes. The speedup of a side
// is against its own time with the first worker count.
func printScaling(names []string, workers []int, results map[string][]pair) {
	mean := func(ratio func(all []pair) float64) float64 {
		sum := 0.0
		for _, name := range names {
			sum += math.Log(ratio(results[name]))
		}
		return math.Exp(sum / float64(len(names)))
	}
	fmt.Println("| Workers | Port over reference | Reference speedup | Port speedup | Reference efficiency | Port efficiency |")
	fmt.Println("|---:|---:|---:|---:|---:|---:|")
	for i, count := range workers {
		ratio := mean(func(all []pair) float64 { return all[i].port / all[i].reference })
		reference := mean(func(all []pair) float64 { return all[0].reference / all[i].reference })
		port := mean(func(all []pair) float64 { return all[0].port / all[i].port })
		share := 100 * float64(workers[0]) / float64(count)
		fmt.Printf("| %d | %.2fx | %.2fx | %.2fx | %.0f%% | %.0f%% |\n", count, ratio, reference, port, share*reference, share*port)
	}
}
