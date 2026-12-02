package lighthouse

import (
	"bufio"
	"compress/gzip"
	"encoding/hex"
	"encoding/json"
	"fmt"
	"os"
	"testing"
)

// TestLRDump writes the decoded pulses and IMU samples of a trace for the Lightroom C solver.
func TestLRDump(t *testing.T) {
	in, out := os.Getenv("LR_IN"), os.Getenv("LR_OUT")
	f, err := os.Open(in)
	if err != nil {
		t.Fatal(err)
	}
	defer f.Close()
	gz, err := gzip.NewReader(f)
	if err != nil {
		t.Fatal(err)
	}
	w, err := os.Create(out)
	if err != nil {
		t.Fatal(err)
	}
	defer w.Close()
	bw := bufio.NewWriter(w)
	defer bw.Flush()
	dec := NewDecoder(ProtocolV2, LightRaw0)
	sc := bufio.NewScanner(gz)
	sc.Buffer(make([]byte, 1<<20), 1<<24)
	var np, ni, ns, nw, tagged int
	for sc.Scan() {
		var rec struct {
			Tick int64  `json:"tick"`
			Data string `json:"data"`
		}
		if json.Unmarshal(sc.Bytes(), &rec) != nil || rec.Data == "" {
			continue
		}
		raw, err := hex.DecodeString(rec.Data)
		if err != nil {
			continue
		}
		entries, _, err := SplitReport(raw)
		if err != nil {
			continue
		}
		for _, e := range entries {
			ev := dec.Entry(e, float64(rec.Tick)/1e7)
			if ev.Tagged {
				tagged++
			}
			for _, p := range ev.Pulse {
				if p.Sensor >= 0 {
					fmt.Fprintf(bw, "P %d %d %d\n", p.Sensor, p.Ticks, p.Length)
					np++
				}
			}
			for _, m := range ev.IMU {
				fmt.Fprintf(bw, "I %d %d %d %d %d %d %d\n", m.Ticks, m.Acc[0], m.Acc[1], m.Acc[2], m.Gyro[0], m.Gyro[1], m.Gyro[2])
				ni++
			}
			ns += len(ev.Sync)
			nw += len(ev.Sweep)
		}
	}
	t.Logf("pulses %d imu %d sync %d sweep %d tagged entries %d", np, ni, ns, nw, tagged)
}
