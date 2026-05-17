package run

import (
	"context"
	"os"
	"path/filepath"
	"strings"
	"testing"
)

// The Run function is largely linear and integrates components
// against real SITL. We test it by exercising the early-failure
// paths: Run validates everything before launching a subprocess, so
// these tests can verify validation behaviour without any real
// MAVLink or autopilot machinery.
//
// Steps 2 onward (launching, MAVLink, flight) are covered by
// integration testing against real SITL when the tool is invoked
// for real.

// --- Test fixtures ---------------------------------------------------------

// withFakeAutopilot creates a fake (executable) autopilot binary at
// <root>/build/sitl/bin/arduplane and returns the root directory.
// The binary is *not* launchable as a real autopilot - it just
// satisfies the executable-bit check.
func withFakeAutopilot(t *testing.T) string {
	t.Helper()
	root := t.TempDir()
	dir := filepath.Join(root, "build", "sitl", "bin")
	if err := os.MkdirAll(dir, 0o755); err != nil {
		t.Fatal(err)
	}
	// Make the fake long-running so launchAutopilot doesn't see it
	// die instantly - but since these tests never get past the
	// validation step, it can also just exit. Use a long sleep so
	// that *if* a test progresses unexpectedly, the autopilot child
	// stays alive long enough for cleanup to happen normally.
	body := "#!/bin/sh\nsleep 60\n"
	if err := os.WriteFile(filepath.Join(dir, "arduplane"), []byte(body), 0o755); err != nil {
		t.Fatal(err)
	}
	return root
}

// withMission writes a minimal valid mission file in a tempdir and
// returns its path.
func withMission(t *testing.T) string {
	t.Helper()
	dir := t.TempDir()
	path := filepath.Join(dir, "mission.waypoints")
	content := "QGC WPL 110\n0\t1\t0\t16\t0\t0\t0\t0\t-35.0\t149.0\t0\t1\n"
	if err := os.WriteFile(path, []byte(content), 0o644); err != nil {
		t.Fatal(err)
	}
	return path
}

// --- Validation tests ------------------------------------------------------

func TestRun_MissingArdupilotRoot(t *testing.T) {
	err := Run(context.Background(), Config{
		MissionFile: withMission(t),
		OutputDir:   t.TempDir(),
	})
	if err == nil || !strings.Contains(err.Error(), "ArdupilotRoot") {
		t.Errorf("expected ArdupilotRoot error, got %v", err)
	}
}

func TestRun_MissingBinary(t *testing.T) {
	// ArdupilotRoot exists but has no build/sitl/bin/arduplane.
	err := Run(context.Background(), Config{
		ArdupilotRoot: t.TempDir(),
		MissionFile:   withMission(t),
		OutputDir:     t.TempDir(),
	})
	if err == nil || !strings.Contains(err.Error(), "autopilot binary") {
		t.Errorf("expected autopilot binary error, got %v", err)
	}
}

func TestRun_NonExecutableBinary(t *testing.T) {
	root := t.TempDir()
	dir := filepath.Join(root, "build", "sitl", "bin")
	if err := os.MkdirAll(dir, 0o755); err != nil {
		t.Fatal(err)
	}
	if err := os.WriteFile(filepath.Join(dir, "arduplane"), []byte("x"), 0o644); err != nil {
		t.Fatal(err)
	}
	err := Run(context.Background(), Config{
		ArdupilotRoot: root,
		MissionFile:   withMission(t),
		OutputDir:     t.TempDir(),
	})
	if err == nil || !strings.Contains(err.Error(), "executable") {
		t.Errorf("expected executable error, got %v", err)
	}
}

func TestRun_BadMissionFile(t *testing.T) {
	bad := filepath.Join(t.TempDir(), "bad.waypoints")
	if err := os.WriteFile(bad, []byte("not a mission file"), 0o644); err != nil {
		t.Fatal(err)
	}
	err := Run(context.Background(), Config{
		ArdupilotRoot: withFakeAutopilot(t),
		MissionFile:   bad,
		OutputDir:     t.TempDir(),
	})
	if err == nil || !strings.Contains(err.Error(), "mission file") {
		t.Errorf("expected mission file error, got %v", err)
	}
}

func TestRun_MissionFileNotFound(t *testing.T) {
	err := Run(context.Background(), Config{
		ArdupilotRoot: withFakeAutopilot(t),
		MissionFile:   "/nonexistent/path.waypoints",
		OutputDir:     t.TempDir(),
	})
	if err == nil || !strings.Contains(err.Error(), "mission file") {
		t.Errorf("expected mission file error, got %v", err)
	}
}

func TestRun_ScriptsDirIsFile(t *testing.T) {
	// Point ScriptsDir at a regular file rather than a directory.
	scriptsFile := filepath.Join(t.TempDir(), "not_a_dir")
	if err := os.WriteFile(scriptsFile, []byte("x"), 0o644); err != nil {
		t.Fatal(err)
	}
	err := Run(context.Background(), Config{
		ArdupilotRoot: withFakeAutopilot(t),
		MissionFile:   withMission(t),
		ScriptsDir:    scriptsFile,
		OutputDir:     t.TempDir(),
	})
	if err == nil || !strings.Contains(err.Error(), "not a directory") {
		t.Errorf("expected 'not a directory' error, got %v", err)
	}
}

// --- copyFile helper -------------------------------------------------------

func TestCopyFile_PreservesContent(t *testing.T) {
	dir := t.TempDir()
	src := filepath.Join(dir, "src")
	dst := filepath.Join(dir, "dst")
	want := "hello world"
	if err := os.WriteFile(src, []byte(want), 0o644); err != nil {
		t.Fatal(err)
	}
	if err := copyFile(src, dst); err != nil {
		t.Fatal(err)
	}
	got, err := os.ReadFile(dst)
	if err != nil {
		t.Fatal(err)
	}
	if string(got) != want {
		t.Errorf("dst content = %q, want %q", got, want)
	}
}

func TestCopyFile_PreservesMode(t *testing.T) {
	dir := t.TempDir()
	src := filepath.Join(dir, "src")
	dst := filepath.Join(dir, "dst")
	if err := os.WriteFile(src, []byte("x"), 0o755); err != nil {
		t.Fatal(err)
	}
	if err := copyFile(src, dst); err != nil {
		t.Fatal(err)
	}
	info, err := os.Stat(dst)
	if err != nil {
		t.Fatal(err)
	}
	// On most systems the executable bits are preserved; we don't
	// pin the exact value because umask varies.
	if info.Mode()&0o100 == 0 {
		t.Errorf("dst mode %v missing owner-executable bit", info.Mode())
	}
}

func TestCopyFile_SourceMissing(t *testing.T) {
	dir := t.TempDir()
	err := copyFile(filepath.Join(dir, "nope"), filepath.Join(dir, "dst"))
	if err == nil {
		t.Error("expected error for missing source")
	}
}
