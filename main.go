// ardusitl is a Go test harness for ArduPilot SITL. See the project
// README for design rationale.
//
// Usage:
//
//	ardusitl \
//	    --ardupilot-root /path/to/ardupilot \
//	    --mission triangle.waypoints \
//	    --scripts vfr_nav/ \
//	    --wind-speed 8 --wind-dir 270 \
//	    --speedup 5 \
//	    --output-dir runs/today \
//	    --timeout 30m
//
// Exit codes: 0 on success, 1 on any failure.
package main

import (
	"context"
	"flag"
	"fmt"
	"os"
	"os/signal"
	"path/filepath"
	"syscall"
	"time"

	"github.com/lvdlvd/ardusitl/internal/run"
)

func main() {
	// Flags. Defaults pick the most common case: CMAC home, no wind,
	// 5x speedup, 30-minute hard cap.
	var (
		ardupilotRoot = flag.String("ardupilot-root", "",
			"path to the ardupilot checkout (required)")
		missionFile = flag.String("mission", "",
			"path to a QGC WPL 110 .waypoints file (required)")
		scriptsDir = flag.String("scripts", "",
			"directory of Lua scripts and data files to stage into the run (optional)")
		outputDir = flag.String("output-dir", "",
			"output directory for this run (default: ./runs/<timestamp>)")

		homeLat     = flag.Float64("home-lat", -35.363261, "home latitude (degrees)")
		homeLon     = flag.Float64("home-lon", 149.165230, "home longitude (degrees)")
		homeAlt     = flag.Float64("home-alt", 584.0, "home altitude (metres AMSL)")
		homeHeading = flag.Float64("home-heading", 353.0, "home heading (degrees from north)")

		windSpeed = flag.Float64("wind-speed", 0, "SITL wind speed (m/s)")
		windDir   = flag.Float64("wind-dir", 0, "SITL wind direction (degrees from north, 'from')")

		speedUp = flag.Float64("speedup", 5.0, "SITL simulation speed multiplier")

		timeout = flag.Duration("timeout", 30*time.Minute,
			"overall wall-clock timeout for the run; 0 disables")
	)
	flag.Usage = func() {
		fmt.Fprintf(os.Stderr, "Usage of %s:\n", os.Args[0])
		flag.PrintDefaults()
		fmt.Fprintln(os.Stderr, "\nSee README.md for the full sequence of operations.")
	}
	flag.Parse()

	// Required flag check. We do this after flag.Parse so --help
	// still works without these.
	missing := []string{}
	if *ardupilotRoot == "" {
		missing = append(missing, "--ardupilot-root")
	}
	if *missionFile == "" {
		missing = append(missing, "--mission")
	}
	if len(missing) > 0 {
		fmt.Fprintf(os.Stderr, "missing required flag(s): %v\n\n", missing)
		flag.Usage()
		os.Exit(1)
	}

	// Default output directory: ./runs/<ISO-ish timestamp>. We pick
	// the format here rather than as a flag default because the
	// flag's default is evaluated once at startup and we want a
	// fresh timestamp for each invocation.
	out := *outputDir
	if out == "" {
		out = filepath.Join("runs", time.Now().Format("20060102_150405"))
	}

	cfg := run.Config{
		ArdupilotRoot: *ardupilotRoot,
		MissionFile:   *missionFile,
		ScriptsDir:    *scriptsDir,
		OutputDir:     out,
		HomeLat:       *homeLat,
		HomeLon:       *homeLon,
		HomeAlt:       *homeAlt,
		HomeHeading:   *homeHeading,
		WindSpeed:     *windSpeed,
		WindDir:       *windDir,
		SpeedUp:       *speedUp,
	}

	// Signal handling: SIGINT or SIGTERM cancels the run context,
	// which propagates through every step and triggers the deferred
	// cleanups in Run(). NotifyContext additionally arranges that a
	// second signal kills the process outright - useful escape hatch
	// if cleanup itself is hanging.
	ctx, stop := signal.NotifyContext(context.Background(),
		syscall.SIGINT, syscall.SIGTERM)
	defer stop()

	// Apply the overall timeout. timeout==0 means no timeout - use
	// the bare ctx in that case so context.WithTimeout doesn't
	// install a noisy "no deadline" cancel.
	if *timeout > 0 {
		var cancel context.CancelFunc
		ctx, cancel = context.WithTimeout(ctx, *timeout)
		defer cancel()
	}

	if err := run.Run(ctx, cfg); err != nil {
		fmt.Fprintf(os.Stderr, "ardusitl: %v\n", err)
		os.Exit(1)
	}
}
