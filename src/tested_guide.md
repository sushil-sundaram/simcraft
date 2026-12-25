# Test kit: how strong are your prints really?

You need the three bars, two round supports (screwdriver shafts are fine), a hanging scale or a bucket with water, and
a ruler. No test machine.

## Print
- 5 bars each of `bar-flat.stl` and `bar-upright.stl`, 3 of `bar-on-edge.stl`. They lie in the files as they must be printed:
  do not turn them.
- Use the filament, nozzle, temperature, walls and infill of your real parts. For solid parts: 100 % infill.
- Let them lie for a day. Write a number on each.

## Break
1. Put the two supports 64 mm apart (middle to middle) and lay the bar over them, its 10 mm side flat.
2. Hang the scale from the middle of the bar on a thin strap.
3. Pull slowly, over about 10 seconds, and note the highest reading before it breaks. Film the scale: it is easier.
4. Weigh or subtract the hook and strap. Wear glasses: upright bars snap.

A bar that bends a lot and never snaps: note the highest reading and write "bent" in the note.

## Bend (stiffness)
With 2 kg (19.6 N) on the middle of a flat bar, measure how far the middle goes down, best with a dial gauge or calipers
against a fixed edge. Measure once with 0.2 kg and once with 2.2 kg and take the difference: that removes the play.

## Enter it
Each result goes in with `record_test` or in the window **Real tests**:

    record_test {"path": "tests.json", "material": "PETG (printed)", "bar": {"direction": "flat"}, "value": 6.4, "unit": "kg"}
    record_test {"path": "tests.json", "material": "PETG (printed)", "bar": {"direction": "flat"}, "quantity": "deflection", "force_n": 19.6, "value": 1.05}

Then `fit_to_tests`. Real parts count too: open the model of the part you broke, with its load, and record the break force.
Bars bent until they break come out stronger than bars pulled apart, by up to half. If your real part is pulled and not
bent, break one of those as well.

## Motor
Run the motor at one steady current and write the temperatures into `motor-warm-up.csv` until they no longer rise. With the
motor's model open, record the last winding temperature as `temperature`.
