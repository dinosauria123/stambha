/*
 * macOS's pointer settings as one store of the gate's POINTER register
 * (stela_contracts::gate::window). The includer has included stela/gate.h.
 */
#pragma once

/* A number of the I/O Registry, or that it holds none. */
struct stela_setting {
	int known;
	int value;
};

/* A 16.16 tracking speed; macOS's slider ends at 3. */
static inline unsigned long long
stela_pointer_speed(struct stela_setting speed)
{
	if (!speed.known || speed.value < 0 || (unsigned long long)speed.value >= STELA_GATE_POINTER_SPEED_NONE) {
		return STELA_GATE_POINTER_SPEED_NONE;
	}
	return (unsigned long long)speed.value;
}

static inline unsigned long long
stela_pointer_settings(struct stela_setting trackpad, struct stela_setting mouse, struct stela_setting corner,
    struct stela_setting clicking)
{
	unsigned long long value = stela_pointer_speed(trackpad) |
	    stela_pointer_speed(mouse) << STELA_GATE_POINTER_MOUSE_SHIFT;
	if (corner.known && (corner.value == 1 || corner.value == 2)) {
		value |= (unsigned long long)corner.value << STELA_GATE_POINTER_CORNER_SHIFT;
	}
	if (clicking.known) {
		value |= (clicking.value ? 2ULL : 1ULL) << STELA_GATE_POINTER_CLICKING_SHIFT;
	}
	return value;
}
