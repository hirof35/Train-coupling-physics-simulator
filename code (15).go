package main

import (
	"fmt"
	"math"
)

type Car struct {
	ID         string
	Mass       float64 // 質量 (t)
	Length     float64 // 車長 (m)
	Pos        float64 // 位置 (m)
	Vel        float64 // 速度 (m/s)
	BrakeMax   float64 // 最大制動力 (kN)
	BrakeRatio float64 // 0.0〜1.0
	Coupled    bool    // 次車両(i+1)と連結済みか
}

type SimConfig struct {
	RestGap      float64
	SpringK      float64
	Damping      float64
	LatchMaxRelV float64
	SlopeRad     float64 // +で上り勾配（Pos増加方向を前とする）
	Gravity      float64 // m/s^2
	StopLimitPos float64 // 過走判定ライン (m)
}

func Step(cars []Car, cfg SimConfig, dt float64, subSteps int) (overrun bool) {
	if len(cars) == 0 || subSteps <= 0 {
		return false
	}
	h := dt / float64(subSteps)
	gradeAccel := -cfg.Gravity * math.Sin(cfg.SlopeRad)

	for s := 0; s < subSteps; s++ {
		forces := make([]float64, len(cars))

		for i := range cars {
			c := &cars[i]
			// 勾配の重力成分
			forces[i] += c.Mass * gradeAccel
			// 転がり抵抗
			forces[i] -= c.Vel * 0.15 * c.Mass
		}

		// バネ連結器・衝突
		for i := 0; i < len(cars)-1; i++ {
			a, b := &cars[i], &cars[i+1]
			gap := (b.Pos - a.Pos) - a.Length
			relV := b.Vel - a.Vel
			if a.Coupled {
				f := cfg.SpringK*(gap-cfg.RestGap) + cfg.Damping*relV
				forces[i] += f
				forces[i+1] -= f
			} else if gap <= 0 {
				f := math.Max(0, cfg.SpringK*2.5*(-gap)-cfg.Damping*1.5*relV)
				forces[i] -= f
				forces[i+1] += f
				if math.Abs(relV) <= cfg.LatchMaxRelV {
					a.Coupled = true
				}
			}
		}

		// ブレーキ力＆静止保持
		for i := range cars {
			c := &cars[i]
			brakeForce := c.BrakeMax * c.BrakeRatio
			if math.Abs(c.Vel) > 0.05 {
				sign := 1.0
				if c.Vel < 0 {
					sign = -1.0
				}
				forces[i] -= sign * brakeForce
			} else if math.Abs(forces[i]) <= brakeForce {
				c.Vel = 0
				forces[i] = 0
			}
			c.Vel += (forces[i] / c.Mass) * h
			c.Pos += c.Vel * h
		}
	}

	return cars[0].Pos+cars[0].Length > cfg.StopLimitPos
}

func main() {
	cfg := SimConfig{
		RestGap: 1.2, SpringK: 180, Damping: 18, LatchMaxRelV: 3.5,
		SlopeRad: 3.0 * math.Pi / 180, Gravity: 9.8, StopLimitPos: 120,
	}
	cars := []Car{
		{ID: "EF510", Mass: 80, Length: 18, Pos: 80, Vel: 8.0, BrakeMax: 140, BrakeRatio: 0.4, Coupled: true},
		{ID: "コキ107", Mass: 50, Length: 20, Pos: 99.2, Vel: 8.0, BrakeMax: 60, BrakeRatio: 0.4},
	}
	for t := 1; t <= 40; t++ {
		overrun := Step(cars, cfg, 0.1, 8)
		if t%5 == 0 || overrun {
			fmt.Printf("t=%.1fs pos=%.1f vel=%.2f overrun=%v\n", float64(t)*0.1, cars[0].Pos, cars[0].Vel, overrun)
		}
	}
}
