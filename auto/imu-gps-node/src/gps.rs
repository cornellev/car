//! No GPS receiver is wired on this board.
//! shortcut: there is no driver; publish this once a receiver exists.

pub fn fix(stamp_ns: u64, latitude_deg: f64, longitude_deg: f64, altitude_m: f64) -> cev_interfaces::GpsFix {
    cev_interfaces::GpsFix {
        header: Some(cev_interfaces::Header {
            stamp_ns,
            frame_id: "wgs84".into(),
            seq: 0,
        }),
        position: Some(cev_interfaces::GeoPoint {
            latitude_deg,
            longitude_deg,
            altitude_m: Some(altitude_m),
        }),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn fix_keeps_the_coordinates() {
        let msg = fix(1, 42.4, -76.4, 250.0);
        let point = msg.position.unwrap();
        assert_eq!(point.latitude_deg, 42.4);
        assert_eq!(point.longitude_deg, -76.4);
        assert_eq!(point.altitude_m, Some(250.0));
    }
}
