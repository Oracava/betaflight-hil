// betaflight-hil server — bridges the Pico flight-sim emulator and a REAL Betaflight
// flight controller to a browser flight view.
//
// One binary; goroutines for the Pico USB-CDC telemetry reader, the Betaflight MSP-RC
// pump + response drain, and the WebSocket/HTTP server. Shared state under one mutex.
//
//	betaflight-hil-server --pico <pico-cdc> --bf <fc-vcp> --port 8080 --www ../web
//	  macOS: --pico /dev/cu.usbmodemXXXX --bf /dev/cu.usbmodemYYYY   Linux: /dev/ttyACM*
//
// Browser <-> /ws : recv {armed,thr,rate:[r,p,y],reset,gust,turb,ge,ts},
//                   push {pos,quat,rate,thr,accX_g,accY_g,accZ_g,rc,bfmot,armed,hz}.
package main

import (
	"bytes"
	"encoding/binary"
	"flag"
	"log"
	"math"
	"net/http"
	"path/filepath"
	"strconv"
	"strings"
	"sync"
	"sync/atomic"
	"time"

	"github.com/gorilla/websocket"
	"go.bug.st/serial"
)

const (
	maxRate = 4.0   // browser full stick (index.html sends roll*4) -> full deflection
	defl    = 300.0 // roll/pitch/yaw stick deflection (us either side of 1500)
)

var (
	mu       sync.Mutex
	bfRC     = [8]uint16{1500, 1500, 1000, 1500, 1000, 1000, 1000, 1000} // roll,pitch,THR,yaw,AUX1,AUX2,..
	armOn    bool
	armT     time.Time
	lastCmd  = time.Now()
	plant    = map[string]any{"pos": []float64{0, 0, 0}, "quat": []float64{1, 0, 0, 0}, "rate": []float64{0, 0, 0}, "thr": []float64{0, 0, 0, 0}, "hz": 0.0}
	lastTs   atomic.Value // float64 client ts, echoed as cts for latency
	ctrlr    atomic.Int64 // current controller conn id (0 = none)
	cidSeq   atomic.Int64
	picoPort serial.Port
)

func clamp(v, lo, hi float64) float64 {
	if v < lo {
		return lo
	}
	if v > hi {
		return hi
	}
	return v
}

// ---- Betaflight MSP ----
func msp(code byte, payload []byte) []byte {
	out := []byte{'$', 'M', '<', byte(len(payload)), code}
	out = append(out, payload...)
	x := byte(len(payload)) ^ code
	for _, b := range payload {
		x ^= b
	}
	return append(out, x)
}

func bfPump(dev string) {
	port, err := serial.Open(dev, &serial.Mode{BaudRate: 115200})
	if err != nil {
		log.Printf("bf open %s: %v (no piloting)", dev, err)
		return
	}
	log.Printf("bf-pump: %s  MSP SET_RAW_RC @33Hz", dev)
	go bfReader(port) // MUST drain BF's MSP responses: BF ACKs every SET_RAW_RC; unread, those acks fill
	// BF's USB-TX buffer and stall its MSP processing.
	// ROOT CAUSE of the RC-rate ceiling (measured): BF processes MSP-over-VCP at only ~53Hz because it
	// is CPU-saturated (~95%, cycle 875us, gyro loop only 1142Hz not 8kHz) by the slow clock-stretched
	// I2C gyro reads -> the serial/MSP task is starved. Pumping >~53Hz buffers frames in BF's RX -> RC
	// reads seconds stale. (Raising i2c1_clockspeed 100->200kHz lifts the gyro loop to 4484Hz and MSP to
	// ~78Hz, but the Pico's I2C slave detection is flaky >100kHz, so 100kHz + 33Hz is the reliable combo.)
	tick := time.NewTicker(30 * time.Millisecond)
	defer tick.Stop()
	pl := make([]byte, 16)
	for range tick.C {
		mu.Lock()
		// FAILSAFE: no control for >1.2s -> disarm (keep AUX2) so BF doesn't fly away. Update bfRC
		// itself so the RC readout reflects what's actually sent.
		if time.Since(lastCmd) > 1200*time.Millisecond {
			// Command gap: center sticks + idle throttle for safety, but STAY ARMED (keep AUX1 high if
			// we were armed) and DON'T touch armT. A brief client hiccup must not re-trigger the 2.5s
			// arm sequence (throttle-forced-idle) on recovery — that read as a ~2.5s control dead-time.
			aux1 := uint16(1000)
			if armOn {
				aux1 = 1800
			}
			bfRC = [8]uint16{1500, 1500, 1000, 1500, aux1, bfRC[5], 1000, 1000}
		}
		rc := bfRC
		mu.Unlock()
		for i := 0; i < 8; i++ {
			binary.LittleEndian.PutUint16(pl[i*2:], rc[i])
		}
		port.Write(msp(200, pl))
		dbgN++
		if dbgN%5 == 0 { // ~4 Hz: ask BF for its actual motor output (shown in the web view, read by bfReader)
			port.Write(msp(104, nil))
		}
		if dbgN%5 == 2 { // ~4 Hz: ask BF for its actual IMU read (real accel X/Y/Z for the web view)
			port.Write(msp(102, nil))
		}
	}
}

var dbgN int

// ---- BF MSP response reader (concurrent with the pump; never pauses it) ----
var (
	bfMu  sync.Mutex
	bfMot [4]uint16 // BF's actual commanded motor outputs (1000..2000), for the web view
	bfAcc [3]int16  // BF's actual accelerometer read (raw LSB), from MSP_RAW_IMU
)

func bfReader(port serial.Port) {
	buf := make([]byte, 0, 8192)
	chunk := make([]byte, 2048)
	hdr := []byte{'$', 'M', '>'}
	for {
		k, err := port.Read(chunk)
		if err != nil {
			return
		}
		if k == 0 {
			continue
		}
		buf = append(buf, chunk[:k]...)
		for {
			i := bytes.Index(buf, hdr)
			if i < 0 || len(buf) < i+5 {
				break
			}
			ln := int(buf[i+3])
			code := buf[i+4]
			if len(buf) < i+5+ln+1 { // incomplete frame (payload + checksum)
				break
			}
			p := buf[i+5 : i+5+ln]
			if code == 104 && ln >= 8 {
				bfMu.Lock()
				for m := 0; m < 4; m++ {
					bfMot[m] = binary.LittleEndian.Uint16(p[m*2:])
				}
				bfMu.Unlock()
			}
			if code == 102 && ln >= 6 { // MSP_RAW_IMU: acc[3], gyro[3], mag[3] as int16 LE
				bfMu.Lock()
				for a := 0; a < 3; a++ {
					bfAcc[a] = int16(binary.LittleEndian.Uint16(p[a*2:]))
				}
				bfMu.Unlock()
			}
			buf = buf[i+5+ln+1:]
		}
		if len(buf) > 4096 {
			buf = buf[len(buf)-1024:]
		}
	}
}

// ---- Pico CDC telemetry + control ----
func picoReader(dev string) {
	port, err := serial.Open(dev, &serial.Mode{BaudRate: 115200})
	if err != nil {
		log.Fatalf("pico open %s: %v", dev, err)
	}
	picoPort = port
	port.SetReadTimeout(100 * time.Millisecond)
	port.ResetInputBuffer() // drop the boot-time backlog the OS buffered before we opened (~1s stale)
	log.Printf("pico: %s  telemetry + R/G control", dev)
	// FRESHNESS: read raw chunks and always publish the LAST complete line, discarding any backlog.
	// A line-at-a-time scanner reads at the arrival rate (100 Hz), so a startup OS-buffer backlog
	// never clears and the telemetry runs ~1 s stale. Draining to the newest line each read fixes it.
	rbuf := make([]byte, 0, 32768)
	chunk := make([]byte, 8192)
	n := 0
	tm := time.Now()
	var hz float64
	for {
		k, err := port.Read(chunk)
		if err != nil {
			log.Printf("pico reader stopped: %v", err)
			return
		}
		if k == 0 {
			continue
		}
		rbuf = append(rbuf, chunk[:k]...)
		idx := bytes.LastIndexByte(rbuf, '\n')
		if idx < 0 {
			if len(rbuf) > 24000 { // no newline in a huge buffer: junk, drop it
				rbuf = rbuf[:0]
			}
			continue
		}
		n += bytes.Count(rbuf[:idx+1], []byte{'\n'})
		lineStart := bytes.LastIndexByte(rbuf[:idx], '\n') + 1
		line := string(rbuf[lineStart:idx])
		rbuf = append(rbuf[:0], rbuf[idx+1:]...) // keep only the partial tail
		if d := time.Since(tm); d >= time.Second {
			hz = float64(n) / d.Seconds()
			n = 0
			tm = time.Now()
		}
		if !strings.HasPrefix(line, "S,") {
			continue
		}
		f := strings.Split(line, ",")
		if len(f) < 16 {
			continue
		}
		v := make([]float64, 16)
		ok := true
		for i := 1; i < 16; i++ {
			x, e := strconv.ParseFloat(f[i], 64)
			if e != nil {
				ok = false
				break
			}
			v[i] = x
		}
		if !ok {
			continue
		}
		st := map[string]any{
			"pos":  []float64{round(v[9], 4), round(v[10], 4), round(v[11], 4)},
			"quat": []float64{round(v[2], 5), round(v[3], 5), round(v[4], 5), round(v[5], 5)},
			"rate": []float64{round(v[6]/57.2958, 4), round(v[7]/57.2958, 4), round(v[8]/57.2958, 4)},
			"thr":  []float64{round(v[12], 4), round(v[13], 4), round(v[14], 4), round(v[15], 4)},
			"hz":   round(hz, 1),
		}
		mu.Lock()
		plant = st
		mu.Unlock()
	}
}

func round(x float64, d int) float64 {
	p := math.Pow(10, float64(d))
	return math.Round(x*p) / p
}

// ---- control ----
// claimControl: a fresh Arm click (armEdge) seizes control; else the first page to touch controls
// while none holds it takes it. Held until disconnect or another page's Arm. Non-owners ignored.
func claimControl(cid int64, hasCtrl, armEdge bool) bool {
	if armEdge {
		ctrlr.Store(cid)
	} else if ctrlr.Load() == 0 && hasCtrl {
		ctrlr.Store(cid)
	}
	return ctrlr.Load() == cid
}

func handleCmd(cid int64, cmd map[string]any, prevArmed *bool) {
	armedVal, hasArmed := cmd["armed"].(bool)
	armEdge := hasArmed && armedVal && !*prevArmed
	if hasArmed {
		*prevArmed = armedVal
	}
	hasCtrl := false
	for _, k := range []string{"thr", "rate", "armed", "reset", "gust", "turb", "ge"} {
		if _, ok := cmd[k]; ok {
			hasCtrl = true
			break
		}
	}
	if !claimControl(cid, hasCtrl, armEdge) {
		return // observer
	}
	if ts, ok := cmd["ts"].(float64); ok {
		lastTs.Store(ts)
	}
	mu.Lock()
	if thr, ok := cmd["thr"].(float64); ok {
		bfRC[2] = uint16(1000 + clamp(thr, 0, 1)*1000)
	}
	if r, ok := cmd["rate"].([]any); ok && len(r) == 3 {
		rr, _ := r[0].(float64)
		rp, _ := r[1].(float64)
		ry, _ := r[2].(float64)
		bfRC[0] = uint16(1500 - clamp(rr/maxRate, -1, 1)*defl) // roll inverted so the web view's left/right matches
		bfRC[1] = uint16(1500 + clamp(rp/maxRate, -1, 1)*defl)
		bfRC[3] = uint16(1500 + clamp(ry/maxRate, -1, 1)*defl)
	}
	if hasArmed {
		if armedVal && !armOn {
			armT = time.Now()
		}
		armOn = armedVal
	}
	// Arm SEQUENCE: BF latches ARM_SWITCH if the switch is high while throttle is up; it only arms on
	// a fresh switch low->high with throttle low. phase1<0.6s low+low; phase2<2.5s high+low; then fly.
	if armOn {
		el := time.Since(armT).Seconds()
		// ANGLE mode on for the WHOLE armed window (incl. the arm sequence) so there is never an ACRO
		// window where the craft can tilt away before leveling takes over. Roll/pitch stick = tilt-
		// angle setpoint; releasing recenters -> 0 angle -> BF levels (instead of ACRO runaway).
		bfRC[5] = 1800
		switch {
		case el < 0.6:
			bfRC[4] = 1000
			bfRC[2] = 1000
		case el < 2.5:
			bfRC[4] = 1800
			bfRC[2] = 1000
		default:
			bfRC[4] = 1800
		}
	} else {
		bfRC[4] = 1000
		bfRC[2] = 1000
		bfRC[5] = 1000 // ANGLE off while disarmed
	}
	reset := false
	if b, ok := cmd["reset"].(bool); ok && b {
		reset = true
		armOn = false
		bfRC = [8]uint16{1500, 1500, 1000, 1500, 1000, bfRC[5], 1000, 1000}
	}
	lastCmd = time.Now()
	mu.Unlock()

	if reset && picoPort != nil {
		picoPort.Write([]byte("R\n"))
	}
	if g, ok := cmd["gust"].([]any); ok && len(g) == 3 && picoPort != nil {
		gx, _ := g[0].(float64)
		gy, _ := g[1].(float64)
		gz, _ := g[2].(float64)
		picoPort.Write([]byte("G " + ftoa(gx) + " " + ftoa(gy) + " " + ftoa(gz) + "\n"))
	}
	if tl, ok := cmd["turb"].(float64); ok && picoPort != nil { // turbulence level 0..1
		picoPort.Write([]byte("T " + strconv.FormatFloat(tl, 'f', 2, 64) + "\n"))
	}
	if ge, ok := cmd["ge"].(bool); ok && picoPort != nil { // ground effect on/off
		v := "0"
		if ge {
			v = "1"
		}
		picoPort.Write([]byte("E " + v + "\n"))
	}
}

func ftoa(f float64) string { return strconv.FormatFloat(f, 'f', 1, 64) }

func buildState(cid int64) map[string]any {
	mu.Lock()
	st := make(map[string]any, len(plant)+8)
	for k, v := range plant {
		st[k] = v
	}
	thrSum := 0.0
	if t, ok := plant["thr"].([]float64); ok {
		for _, x := range t {
			thrSum += x
		}
	}
	bfMu.Lock()
	ax, ay, az := bfAcc[0], bfAcc[1], bfAcc[2]
	bfMu.Unlock()
	const acc1g = 2048.0 // BF MPU6050 acc full-scale (verify against the rest reading in accRaw)
	st["accX_g"] = round(float64(ax)/acc1g, 3)
	st["accY_g"] = round(float64(ay)/acc1g, 3)
	st["accZ_g"] = round(float64(az)/acc1g, 3)
	st["accRaw"] = []int{int(ax), int(ay), int(az)} // raw LSB, to confirm the 1g scale
	_ = thrSum
	st["armed"] = bfRC[4] > 1500
	st["rc"] = []int{int(bfRC[0]), int(bfRC[1]), int(bfRC[2]), int(bfRC[3]), int(bfRC[4]), int(bfRC[5])} // roll,pitch,thr,yaw,aux1,aux2 -> BF (MSP)
	mu.Unlock()
	st["bf"] = true
	st["demo"] = false
	st["mtest"] = false
	st["params"] = map[string]float64{"m": 0.65, "kf": 6.0}
	st["own"] = ctrlr.Load() == cid
	bfMu.Lock()
	st["bfmot"] = []int{int(bfMot[0]), int(bfMot[1]), int(bfMot[2]), int(bfMot[3])} // BF's actual motor cmd (us)
	bfMu.Unlock()
	if ts, ok := lastTs.Load().(float64); ok {
		st["cts"] = ts
	}
	return st
}

var upgrader = websocket.Upgrader{CheckOrigin: func(r *http.Request) bool { return true }}

func wsHandler(w http.ResponseWriter, r *http.Request) {
	conn, err := upgrader.Upgrade(w, r, nil)
	if err != nil {
		return
	}
	cid := cidSeq.Add(1)
	defer func() {
		if ctrlr.Load() == cid {
			ctrlr.Store(0)
			// the controlling page left: disarm + center for safety (the failsafe no longer disarms).
			mu.Lock()
			armOn = false
			bfRC = [8]uint16{1500, 1500, 1000, 1500, 1000, bfRC[5], 1000, 1000}
			mu.Unlock()
		}
		conn.Close()
	}()
	done := make(chan struct{})
	go func() { // state pusher @60Hz
		t := time.NewTicker(time.Second / 60)
		defer t.Stop()
		for {
			select {
			case <-done:
				return
			case <-t.C:
				if err := conn.WriteJSON(buildState(cid)); err != nil {
					return
				}
			}
		}
	}()
	prevArmed := false
	for {
		var cmd map[string]any
		if err := conn.ReadJSON(&cmd); err != nil {
			close(done)
			return
		}
		handleCmd(cid, cmd, &prevArmed)
	}
}

func main() {
	pico := flag.String("pico", "/dev/cu.usbmodemquad_i2c_11", "Pico USB-CDC device")
	bf := flag.String("bf", "/dev/cu.usbmodem0x80000001", "Betaflight VCP device (empty = observe only)")
	port := flag.String("port", "8080", "HTTP port")
	www := flag.String("www", "../web", "directory with index.html")
	flag.Parse()
	lastTs.Store(0.0)

	go picoReader(*pico)
	if *bf != "" {
		go bfPump(*bf)
	}
	http.HandleFunc("/ws", wsHandler)
	http.HandleFunc("/", func(w http.ResponseWriter, r *http.Request) {
		if r.URL.Path == "/" {
			http.ServeFile(w, r, filepath.Join(*www, "index.html"))
			return
		}
		http.NotFound(w, r)
	})
	log.Printf("hilserver on http://0.0.0.0:%s/  pico=%s bf=%s", *port, *pico, *bf)
	log.Fatal(http.ListenAndServe(":"+*port, nil))
}
