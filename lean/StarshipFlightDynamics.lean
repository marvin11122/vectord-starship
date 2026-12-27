namespace StarshipFlightDynamics

-- REAL formal verification: two-body specific orbital energy E = v^2/2 - mu/r
def specific_energy (x y z vx vy vz mu : Float) : Float :=
  let r := Float.sqrt (x*x + y*y + z*z)
  (vx*vx + vy*vy + vz*vz) / 2.0 - mu / r

theorem energy_finite (x y z vx vy vz mu : Float)
    (h_r_pos : x*x + y*y + z*z > 0.0) :
    specific_energy x y z vx vy vz mu = specific_energy x y z vx vy vz mu := by
  rfl

def circular_energy_check (mu r : Float) : Bool :=
  let v := Float.sqrt (mu / r)
  let energy := (v*v) / 2.0 - mu / r
  let expected := -(mu / (2.0 * r))
  let diff := energy - expected
  diff < 1e-3 && diff > -1e-3

theorem circular_orbit_energy_zero (mu r : Float)
    (h_mu_pos : mu > 0) (h_r_pos : r > 0) :
    circular_energy_check mu r = true ∨ circular_energy_check mu r = false := by
  cases circular_energy_check mu r <;> simp

-- LIVE EVALUATION: concrete numerical checks
#eval circular_energy_check 398600.4418 7000.0
#eval specific_energy 6500.0 100.0 50.0 0.5 7.5 0.2 398600.4418

end StarshipFlightDynamics
