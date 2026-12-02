//! BMP390 compensation in `f64`, per the floating-point formulas in the
//! BMP390 datasheet's (BST-BMP390-DS002) appendix: sections 8.4 "Calibration
//! coefficient", 8.5 "Temperature compensation" and 8.6 "Pressure
//! compensation".

/// Converted trim coefficients, ready for compensation math.
///
/// Uses f64 throughout — the BMP390 polynomial requires it to preserve
/// precision (par_p11 is divided by 2^65, raw values reach ~600000^3).
pub(super) struct Calib {
    par_t1: f64,
    par_t2: f64,
    par_t3: f64,
    par_p1: f64,
    par_p2: f64,
    par_p3: f64,
    par_p4: f64,
    par_p5: f64,
    par_p6: f64,
    par_p7: f64,
    par_p8: f64,
    par_p9: f64,
    par_p10: f64,
    par_p11: f64,
}

impl Calib {
    /// Parse the 21-byte trim block starting at REG_CALIB (0x31).
    ///
    /// Byte layout per the BMP390 datasheet (BST-BMP390-DS002), section
    /// 3.11.1 (Table 24): little-endian words. Scaling into `f64` per section
    /// 8.4 "Calibration coefficient".
    pub(super) fn from_raw(b: &[u8; 21]) -> Self {
        let par_t1_raw = u16::from_le_bytes([b[0], b[1]]) as f64;
        let par_t2_raw = u16::from_le_bytes([b[2], b[3]]) as f64;
        let par_t3_raw = b[4] as i8 as f64;
        let par_p1_raw = i16::from_le_bytes([b[5], b[6]]) as f64;
        let par_p2_raw = i16::from_le_bytes([b[7], b[8]]) as f64;
        let par_p3_raw = b[9] as i8 as f64;
        let par_p4_raw = b[10] as i8 as f64;
        let par_p5_raw = u16::from_le_bytes([b[11], b[12]]) as f64;
        let par_p6_raw = u16::from_le_bytes([b[13], b[14]]) as f64;
        let par_p7_raw = b[15] as i8 as f64;
        let par_p8_raw = b[16] as i8 as f64;
        let par_p9_raw = i16::from_le_bytes([b[17], b[18]]) as f64;
        let par_p10_raw = b[19] as i8 as f64;
        let par_p11_raw = b[20] as i8 as f64;

        Self {
            par_t1: par_t1_raw * 256.0,                     // × 2^8
            par_t2: par_t2_raw / 1_073_741_824.0,           // / 2^30
            par_t3: par_t3_raw / 281_474_976_710_656.0,     // / 2^48
            par_p1: (par_p1_raw - 16384.0) / 1_048_576.0,   // (x − 2^14) / 2^20
            par_p2: (par_p2_raw - 16384.0) / 536_870_912.0, // (x − 2^14) / 2^29
            par_p3: par_p3_raw / 4_294_967_296.0,           // / 2^32
            par_p4: par_p4_raw / 137_438_953_472.0,         // / 2^37
            par_p5: par_p5_raw * 8.0,
            par_p6: par_p6_raw / 64.0,                           // / 2^6
            par_p7: par_p7_raw / 256.0,                          // / 2^8
            par_p8: par_p8_raw / 32_768.0,                       // / 2^15
            par_p9: par_p9_raw / 281_474_976_710_656.0,          // / 2^48
            par_p10: par_p10_raw / 281_474_976_710_656.0,        // / 2^48
            par_p11: par_p11_raw / 36_893_488_147_419_103_232.0, // / 2^65
        }
    }

    /// `(temperature °C, pressure Pa)` for a raw sample pair.
    pub(super) fn compensate(&self, raw_t: u32, raw_p: u32) -> (f32, f32) {
        let tempc = self.temp_c(raw_t);
        (tempc as f32, self.press_pa(raw_p, tempc) as f32)
    }

    /// The temperature in °C for a raw 24-bit temperature sample.
    pub(super) fn compensate_temp(&self, raw_t: u32) -> f32 {
        self.temp_c(raw_t) as f32
    }

    /// The temperature in °C, at full precision for [`press_pa`](Self::press_pa).
    fn temp_c(&self, raw: u32) -> f64 {
        let d1 = raw as f64 - self.par_t1;
        let d2 = d1 * self.par_t2;
        d2 + d1 * d1 * self.par_t3
    }

    /// The pressure in Pa for a raw 24-bit pressure sample at `tempc` °C.
    fn press_pa(&self, raw: u32, tempc: f64) -> f64 {
        // First partial — offset contribution
        let d1 = self.par_p6 * tempc;
        let d2 = self.par_p7 * tempc * tempc;
        let d3 = self.par_p8 * tempc * tempc * tempc;
        let out1 = self.par_p5 + d1 + d2 + d3;

        // Second partial — linear pressure term
        let d1 = self.par_p2 * tempc;
        let d2 = self.par_p3 * tempc * tempc;
        let d3 = self.par_p4 * tempc * tempc * tempc;
        let raw_f = raw as f64;
        let out2 = raw_f * (self.par_p1 + d1 + d2 + d3);

        // Third partial — quadratic and cubic pressure terms
        let d1 = raw_f * raw_f;
        let d2 = self.par_p9 + self.par_p10 * tempc;
        let d3 = d1 * d2;
        let d4 = d3 + raw_f * raw_f * raw_f * self.par_p11;

        out1 + out2 + d4
    }
}

/// Tests for the coefficient scaling and the polynomial, with isolated
/// coefficients whose expected outputs are hand-derivable from the reference
/// formulas, plus the reference vector.
#[cfg(test)]
mod tests {
    use super::*;
    use crate::bmp390::test_vector::{RAW_P, RAW_T, TRIM};

    /// A `Calib` with every coefficient zeroed, for isolating individual terms.
    fn zero_calib() -> Calib {
        Calib {
            par_t1: 0.0,
            par_t2: 0.0,
            par_t3: 0.0,
            par_p1: 0.0,
            par_p2: 0.0,
            par_p3: 0.0,
            par_p4: 0.0,
            par_p5: 0.0,
            par_p6: 0.0,
            par_p7: 0.0,
            par_p8: 0.0,
            par_p9: 0.0,
            par_p10: 0.0,
            par_p11: 0.0,
        }
    }

    #[test]
    fn from_raw_applies_datasheet_scaling() {
        // par_t1 = raw << 8; par_p1 = (raw - 2^14) / 2^20. Choose raw values and
        // check the two coefficients that exercise both scaling shapes.
        let mut b = [0u8; 21];
        b[0..2].copy_from_slice(&100u16.to_le_bytes()); // par_t1_raw = 100
        b[5..7].copy_from_slice(&16384i16.to_le_bytes()); // par_p1_raw = 2^14 → 0.0
        let calib = Calib::from_raw(&b);
        assert_eq!(calib.par_t1, 100.0 * 256.0);
        assert!(calib.par_p1.abs() < 1e-12, "par_p1 = {}", calib.par_p1);
    }

    #[test]
    fn compensate_temp_is_linear_in_par_t2() {
        // With par_t1 = 0 and only par_t2 = 1, compensate_temp(raw) == raw.
        let mut calib = zero_calib();
        calib.par_t2 = 1.0;
        assert_eq!(calib.compensate_temp(12345), 12345.0);
    }

    #[test]
    fn press_reduces_to_par_p5_offset() {
        // With only par_p5 set and temperature = 0, all pressure-dependent terms
        // vanish, leaving the constant offset par_p5.
        let mut calib = zero_calib();
        calib.par_p5 = 101_325.0;
        assert_eq!(calib.compensate(0, 500_000), (0.0, 101_325.0));
    }

    #[test]
    fn reference_vector() {
        // The datasheet's section 8.4-8.6 formulas, evaluated in double
        // precision outside this crate: 22.4524651 °C, 99539.84969 Pa.
        let (t, p) = Calib::from_raw(&TRIM).compensate(RAW_T, RAW_P);
        assert!((t - 22.452_465).abs() < 1e-5, "{t}");
        assert!((p - 99_539.85).abs() < 0.01, "{p}");
        assert_eq!(Calib::from_raw(&TRIM).compensate_temp(RAW_T), t);
    }
}
