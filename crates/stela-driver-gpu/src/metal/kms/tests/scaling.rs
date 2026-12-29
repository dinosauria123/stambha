//! Outputs with no mode of the display's size: scaled into a larger native
//! mode, else dark.
use super::outputs::{at, two_monitors};
use super::*;

/// What each of `outputs` runs for a display taken before the guest's mode
/// is set: the size [`plan`] picks, and each output's [`Fit`], the one that
/// gives the guest's mode in its own mode.
fn shown(outputs: &[&[ModeInfo]]) -> ((u32, u32), Vec<Fit>) {
    let any: Fits<'_> = &|_, _, _| true;
    let (size, gives) = plan(outputs, Wanted::Native((1920, 1080)), any).unwrap();
    let fits = outputs
        .iter()
        .enumerate()
        .map(|(index, modes)| match index == gives {
            true => Fit::Mode(mode_of(modes, size, any).unwrap()),
            false => fit(modes, size),
        })
        .collect();
    (size, fits)
}

#[test]
fn each_output_runs_a_mode_of_the_shared_size_or_a_larger_native_one() {
    let qhd = [at(2560, 1440, PREFERRED, 144), at(1920, 1080, 0, 60)];
    let fhd = [at(1920, 1080, PREFERRED, 60), at(1280, 720, 0, 60)];
    // The same monitor twice, and two that share a listed size: each runs
    // its own mode, nothing is scaled, as before.
    assert_eq!(
        shown(&[&qhd, &qhd]),
        ((2560, 1440), vec![Fit::Mode(qhd[0]); 2])
    );
    assert_eq!(
        shown(&[&qhd, &fhd]),
        ((1920, 1080), vec![Fit::Mode(qhd[1]), Fit::Mode(fhd[0])])
    );
    // No shared size, the smaller one first: the larger is scaled.
    let wide = [at(3440, 1440, PREFERRED, 100), at(2560, 1440, 0, 60)];
    let tall = [at(1920, 1200, PREFERRED, 60), at(1600, 1200, 0, 60)];
    assert_eq!(
        shown(&[&fhd, &wide]),
        ((1920, 1080), vec![Fit::Mode(fhd[0]), Fit::Scaled(wide[0])])
    );
    assert_eq!(
        shown(&[&fhd, &tall]),
        ((1920, 1080), vec![Fit::Mode(fhd[0]), Fit::Scaled(tall[0])])
    );
    // The larger one first: the smaller would need shrinking.
    assert_eq!(
        shown(&[&wide, &fhd]),
        ((3440, 1440), vec![Fit::Mode(wide[0]), Fit::Smaller(fhd[0])])
    );
    // A portrait panel is narrower than a landscape picture.
    let portrait = [at(1080, 1920, PREFERRED, 60)];
    assert_eq!(
        shown(&[&fhd, &portrait]),
        (
            (1920, 1080),
            vec![Fit::Mode(fhd[0]), Fit::Smaller(portrait[0])]
        )
    );
    assert_eq!(fit(&[], (1920, 1080)), Fit::Nothing);
}

#[test]
fn the_picture_keeps_its_shape_in_the_native_mode() {
    // Same shape: the whole raster.
    assert_eq!(letterbox((1920, 1080), (3840, 2160)), (3840, 2160));
    assert_eq!(letterbox((1920, 1080), (2560, 1440)), (2560, 1440));
    // Taller: bars above and below; wider: bars at the sides.
    assert_eq!(letterbox((1920, 1080), (1920, 1200)), (1920, 1080));
    assert_eq!(letterbox((1920, 1080), (3440, 1440)), (2560, 1440));
    assert_eq!(letterbox((1920, 1200), (2560, 1440)), (2304, 1440));
    assert_eq!(letterbox((0, 0), (2560, 1440)), (2560, 1440));
}

#[test]
fn the_native_mode_is_the_preferred_one_else_the_largest_progressive() {
    let interlaced = ModeInfo {
        flags: INTERLACED,
        ..at(1920, 1080, PREFERRED, 60)
    };
    let modes = [
        interlaced,
        at(1600, 1200, 0, 60),
        at(1920, 1080, 0, 75),
        ModeInfo {
            clock: 1,
            ..at(1920, 1080, 0, 75)
        },
        at(1920, 1080, 0, 60),
    ];
    // No progressive preferred mode: the widest, then fastest, the last
    // of equals.
    assert_eq!(native(&modes), Some(modes[3]));
    let preferred = [at(1600, 1200, 0, 60), at(1280, 1024, PREFERRED, 60)];
    assert_eq!(native(&preferred), Some(preferred[1]));
    assert_eq!(native(&[]), None);
}

/// Connector 50 lists only the small size and gives the picture; connector
/// 51's monitor is larger and lists no mode of it.
fn unshared() -> Card {
    let mut card = Card::new(vec![at(8, 6, PREFERRED, 60), at(6, 6, 0, 60)]);
    card.first = vec![at(4, 2, PREFERRED, 75)];
    card.first_connected = true;
    card.scaler = true;
    card
}

#[test]
fn an_output_with_no_mode_of_the_size_is_scaled_into_its_native_mode() {
    let mut card = unshared();
    let picture = card.first[0];
    let front;
    {
        let display =
            Display::take_fitting(&mut card, Wanted::Native((4, 2)), &|_, _, _| true).unwrap();
        assert_eq!(display.size(), (4, 2));
        assert_eq!(display.refresh_millihertz(), 75_000);
        assert_eq!((display.outputs(), display.unshown()), (2, 0));
        let scaled: Vec<Scaled> = display.scaled().collect();
        assert_eq!(
            scaled,
            [Scaled {
                native: (8, 6),
                picture: (8, 4)
            }]
        );
        assert_eq!((display.smaller(), display.refused()), (0, None));
        front = display.buffers[0].framebuffer;
    }
    // Its controller takes the first output's mode as the picture, on the
    // same buffer, with "Full aspect" set before it is lit.
    assert_eq!(card.set, Some((picture, front)));
    assert_eq!(card.scalings, [(51, SCALE_ASPECT)]);
    assert_eq!(card.lit_scaling, [(40, SCALE_NONE), (41, SCALE_ASPECT)]);
}

#[test]
fn an_output_that_cannot_scale_or_would_shrink_stays_dark() {
    // No scaling property: dark, as before, its properties read.
    let mut card = unshared();
    card.scaler = false;
    {
        let display =
            Display::take_fitting(&mut card, Wanted::Native((4, 2)), &|_, _, _| true).unwrap();
        assert_eq!((display.outputs(), display.unshown()), (1, 1));
        assert_eq!(display.smaller(), 0);
    }
    assert_eq!((card.set, card.property_reads), (None, 1));
    assert!(card.scalings.is_empty());

    // The larger monitor gives the picture: the smaller one would need
    // shrinking, and its properties are not read.
    let mut lit = unshared();
    lit.lit = 51;
    {
        let display =
            Display::take_fitting(&mut lit, Wanted::Native((4, 2)), &|_, _, _| true).unwrap();
        assert_eq!(display.size(), (8, 6));
        assert_eq!((display.outputs(), display.unshown()), (1, 1));
        assert_eq!(display.smaller(), 1);
    }
    assert_eq!(lit.set_40, None);
    assert_eq!(lit.property_requests(), 0);

    // A refused scaling: dark, the refusal kept for the report.
    let mut refused = unshared();
    refused.scaling_error = Some(-22);
    {
        let display =
            Display::take_fitting(&mut refused, Wanted::Native((4, 2)), &|_, _, _| true).unwrap();
        assert_eq!((display.outputs(), display.unshown()), (1, 1));
        assert_eq!(display.refused(), Some(Error::Request(-22)));
    }
    assert_eq!(refused.set, None);

    // A refused mode set puts the scaling back.
    let mut unset = unshared();
    unset.refused_crtc = Some(41);
    {
        let display =
            Display::take_fitting(&mut unset, Wanted::Native((4, 2)), &|_, _, _| true).unwrap();
        assert_eq!((display.outputs(), display.unshown()), (1, 1));
        assert_eq!(display.refused(), Some(Error::Request(-22)));
    }
    assert_eq!(unset.scalings, [(51, SCALE_ASPECT), (51, SCALE_NONE)]);
}

#[test]
fn one_monitor_or_monitors_that_share_a_size_ask_nothing_of_the_scaler() {
    let mut single = Card::new(vec![at(4, 2, PREFERRED, 60)]);
    single.scaler = true;
    {
        let display =
            Display::take_fitting(&mut single, Wanted::Native((4, 2)), &|_, _, _| true).unwrap();
        assert_eq!(display.scaled().count(), 0);
    }
    assert_eq!(single.property_requests(), 0);

    let mut shared = two_monitors();
    shared.scaler = true;
    {
        let mut display =
            Display::take_fitting(&mut shared, Wanted::Native((4, 2)), &|_, _, _| true).unwrap();
        assert_eq!((display.outputs(), display.scaled().count()), (2, 0));
        display.present(&[7; 96]).unwrap();
        let _node = display.release();
    }
    assert_eq!(shared.property_requests(), 0);
    assert_eq!(shared.lit_scaling, [(40, SCALE_NONE), (41, SCALE_NONE)]);
}

#[test]
fn a_larger_monitor_connected_later_joins_scaled_and_is_set_back_on_release() {
    let mut card = unshared();
    card.connected = false;
    {
        let mut display = Display::take(&mut card, (4, 2)).unwrap();
        assert_eq!(display.outputs(), 1);
        display.drm.connected = true;
        let joined = Watched {
            joined: 1,
            scaled: 1,
            ..Watched::default()
        };
        assert_eq!(display.watch(), joined);
        assert_eq!(display.scaled().count(), 1);
        let _node = display.release();
    }
    assert_eq!(card.scalings, [(51, SCALE_ASPECT), (51, SCALE_NONE)]);
    assert_eq!(card.scaling, [SCALE_NONE; 2]);

    // A smaller one stays dark, counted as such.
    let mut small = unshared();
    small.connected = false;
    small.first = vec![at(8, 6, PREFERRED, 60)];
    small.modes = vec![at(4, 2, PREFERRED, 60)];
    let mut display = Display::take(&mut small, (8, 6)).unwrap();
    display.drm.connected = true;
    let dark = Watched {
        unshown: 1,
        smaller: 1,
        ..Watched::default()
    };
    for _ in 1..RESTORE_TRIES {
        assert_eq!(display.watch(), Watched::default());
    }
    assert_eq!(display.watch(), dark);
    assert_eq!(display.drm.property_requests(), 0);
}

#[test]
fn a_scaled_output_reconnected_to_a_monitor_with_the_size_runs_it_unscaled() {
    let mut card = unshared();
    let front;
    {
        let mut display =
            Display::take_fitting(&mut card, Wanted::Native((4, 2)), &|_, _, _| true).unwrap();
        front = display.buffers[0].framebuffer;
        display.drm.connected = false;
        let lost = Watched {
            lost: 1,
            ..Watched::default()
        };
        assert_eq!(display.watch(), lost);
        // The same larger monitor again: scaled again.
        display.drm.connected = true;
        let rescaled = Watched {
            restored: 1,
            scaled: 1,
            ..Watched::default()
        };
        assert_eq!(display.watch(), rescaled);
        display.drm.connected = false;
        display.watch();
        // Another one, which has the size: its own mode, the scaling put
        // back once its controller is off.
        display.drm.modes = vec![at(8, 6, PREFERRED, 60), at(4, 2, 0, 60)];
        display.drm.connected = true;
        let restored = Watched {
            restored: 1,
            ..Watched::default()
        };
        assert_eq!(display.watch(), restored);
        assert_eq!(display.scaled().count(), 0);
    }
    assert_eq!(card.set, Some((at(4, 2, 0, 60), front)));
    assert_eq!(
        card.scalings,
        [(51, SCALE_ASPECT), (51, SCALE_ASPECT), (51, SCALE_NONE)]
    );
    assert_eq!(
        card.lit_scaling[1..],
        [(41, SCALE_ASPECT), (41, SCALE_ASPECT), (41, SCALE_NONE)]
    );
}

/// A size smaller than the panel that it lists no mode of
/// (`--display-size`, a 3120x2080 laptop panel asked for 1560x1040): the
/// panel gets a mode of that size in its native timing, which its scaler
/// fills, with "Full aspect" set before it is lit; the picture is that
/// size, at the panel's refresh.
#[test]
fn a_smaller_size_the_panel_lists_no_mode_of_is_scaled_into_its_native_mode() {
    let native = ModeInfo {
        clock: 600,
        timing_h: [9, 10, 100, 0],
        timing_v: [7, 8, 100, 0],
        ..at(8, 6, PREFERRED, 60)
    };
    let mut card = Card::new(vec![native]);
    card.scaler = true;
    let front;
    {
        let display =
            Display::take_fitting(&mut card, Wanted::Size((4, 3)), &|_, _, _| true).unwrap();
        assert_eq!(display.size(), (4, 3));
        assert_eq!(display.refresh_millihertz(), 60_000);
        assert_eq!(
            display.scaled_first(),
            Some(Scaled {
                native: (8, 6),
                picture: (8, 6)
            })
        );
        // Made, as a slowed panel's mode is, but not slowed.
        assert_eq!(display.slowed().count(), 0);
        front = display.buffers[0].framebuffer;
    }
    let (set, framebuffer) = card.set.unwrap();
    assert_eq!(framebuffer, front);
    assert_eq!(size_of_mode(&set), (4, 3));
    assert_eq!(
        (set.clock, set.timing_h, set.timing_v),
        (600, [9, 10, 100, 0], [7, 8, 100, 0])
    );
    assert_eq!(set.kind, USER_DEFINED);
    assert_eq!(&set.name[0][..4], b"4x3\0");
    assert_eq!(card.scalings, [(51, SCALE_ASPECT)]);

    // With no scaler, or a size past the panel's, the panel's own mode.
    for (scaler, wanted) in [(false, (4, 3)), (true, (16, 12)), (true, (8, 7))] {
        let mut card = Card::new(vec![native]);
        card.scaler = scaler;
        {
            let display =
                Display::take_fitting(&mut card, Wanted::Size(wanted), &|_, _, _| true).unwrap();
            assert_eq!(display.size(), (8, 6), "{scaler} {wanted:?}");
            assert_eq!(display.scaled_first(), None);
        }
        assert!(card.scalings.is_empty());
    }

    // A size the panel lists runs that mode, unscaled.
    let mut listed = Card::new(vec![native, at(4, 3, 0, 60)]);
    listed.scaler = true;
    {
        let display =
            Display::take_fitting(&mut listed, Wanted::Size((4, 3)), &|_, _, _| true).unwrap();
        assert_eq!((display.size(), display.scaled_first()), ((4, 3), None));
    }
    assert!(listed.scalings.is_empty());
}

/// A driver that refuses the made mode leaves no display, not the panel's
/// own mode, so whoever chose the size on its own takes the native mode
/// after it, which the refused take left free to set.
#[test]
fn a_refused_made_mode_fails_the_take_and_the_native_mode_can_follow() {
    let native = at(8, 6, PREFERRED, 60);
    let mut card = Card::new(vec![native]);
    card.scaler = true;
    card.set_error = Some(-22);
    let refused = Display::take_fitting(&mut card, Wanted::Size((4, 3)), &|_, _, _| true)
        .map(|display| display.size());
    assert_eq!(refused, Err(Error::Request(-22)));
    let own = Display::take_fitting(&mut card, Wanted::Native((8, 6)), &|_, _, _| true)
        .map(|display| (display.size(), display.scaled_first()));
    assert_eq!(own, Ok(((8, 6), None)));
    assert_eq!(card.set.map(|(mode, _)| mode), Some(native));
}

/// A laptop panel on i915, whose scaling mode offers no "None", runs the
/// smaller picture again when it is detected again.
#[test]
fn a_panel_that_always_scales_shows_the_smaller_picture_again_when_it_returns() {
    let mut card = Card::new(vec![at(8, 6, PREFERRED, 60)]);
    card.scaler = true;
    card.always_scales = true;
    let mut display =
        Display::take_fitting(&mut card, Wanted::Size((4, 3)), &|_, _, _| true).unwrap();
    assert_eq!(display.size(), (4, 3));
    display.drm.connected = false;
    let lost = Watched {
        lost: 1,
        ..Watched::default()
    };
    assert_eq!(display.watch(), lost);
    display.drm.connected = true;
    let restored = Watched {
        restored: 1,
        scaled: 1,
        ..Watched::default()
    };
    assert_eq!(display.watch(), restored);
    assert_eq!(display.scaled().count(), 1);
}

#[test]
fn a_scaled_mode_keeps_the_native_timing_and_names_its_size() {
    let native = ModeInfo {
        clock: 593_450,
        hdisplay: 3120,
        timing_h: [3168, 3200, 3280, 0],
        vdisplay: 2080,
        timing_v: [2083, 2093, 2112, 0],
        kind: PREFERRED,
        ..ModeInfo::default()
    };
    let half = scaled_mode(&native, (1560, 1040)).unwrap();
    assert_eq!(size_of_mode(&half), (1560, 1040));
    assert_eq!(refresh(&half), refresh(&native));
    assert_eq!(&half.name[0][..], b"1560x104");
    assert_eq!(&half.name[1][..2], b"0\0");
    assert_eq!(scaled_mode(&native, (3120, 2080)), None);
    assert_eq!(scaled_mode(&native, (3840, 2160)), None);
    assert_eq!(scaled_mode(&native, (0, 1040)), None);
}
