/*
 * Tells the gate macOS's pointer settings, which no pointing device is given:
 * the host moves the pointer itself, so it applies them.
 *
 * Both dictionaries are replaced whole when a setting changes, never changed
 * in place (IOHIDSystem::setParamPropertiesPostGated and
 * AppleMultitouchDevice::setPreferences copy, merge, then set the property),
 * so a retained one is safe to read.
 */
#include "StelaGPU.h"

#include <IOKit/IOLib.h>
#include <stela/gate.h>

#include "pointer_settings.h"

/* How often the settings are looked at, in milliseconds. */
static const unsigned kPointerPoll = 1000;
/* Looks between searches for a service that is absent. */
static const unsigned kPointerSearch = 5;

/* Number or boolean `key` of `dictionary`, which may be null. */
static stela_setting
setting(OSDictionary *dictionary, const char *key)
{
	OSObject *object = dictionary ? dictionary->getObject(key) : nullptr;
	if (auto number = OSDynamicCast(OSNumber, object)) {
		return {1, int(number->unsigned32BitValue())};
	}
	if (auto boolean = OSDynamicCast(OSBoolean, object)) {
		return {1, boolean->isTrue()};
	}
	return {0, 0};
}

/* A service of class `name`, retained, or null. */
static IOService *
find(const char *name)
{
	OSDictionary *matching = IOService::serviceMatching(name);
	if (!matching) {
		return nullptr;
	}
	IOService *service = IOService::copyMatchingService(matching);
	matching->release();
	return service;
}

/* Dictionary `key` of `service`, retained, or null. */
static OSDictionary *
copyDictionary(IOService *service, const char *key)
{
	OSObject *object = service ? service->copyProperty(key) : nullptr;
	auto dictionary = OSDynamicCast(OSDictionary, object);
	if (object && !dictionary) {
		object->release();
	}
	return dictionary;
}

void
StelaGPU::watchPointer(void *parameter, wait_result_t)
{
	auto gpu = static_cast<StelaGPU *>(parameter);
	IOService *system = nullptr;
	IOService *trackpad = nullptr;
	uint64_t told = ~uint64_t(0);
	for (unsigned look = 0; !gpu->isStopping(); look++) {
		if (trackpad && trackpad->isInactive()) {
			OSSafeReleaseNULL(trackpad);
		}
		if (look % kPointerSearch == 0) {
			if (!system) {
				system = find("IOHIDSystem");
			}
			if (!trackpad) {
				trackpad = find("AppleMultitouchDevice");
			}
		}
		OSDictionary *parameters = copyDictionary(system, "HIDParameters");
		OSDictionary *preferences = copyDictionary(trackpad, "MultitouchPreferences");
		stela_setting corner = setting(preferences, "TrackpadCornerSecondaryClick");
		if (!corner.known) {
			corner = setting(parameters, "TrackpadCornerSecondaryClick");
		}
		stela_setting clicking = setting(preferences, "Clicking");
		if (!clicking.known) {
			clicking = setting(parameters, "Clicking");
		}
		uint64_t settings = stela_pointer_settings(setting(parameters, "HIDTrackpadAcceleration"),
		    setting(parameters, "HIDMouseAcceleration"), corner, clicking);
		OSSafeReleaseNULL(parameters);
		OSSafeReleaseNULL(preferences);
		if (settings != told) {
			IOLockLock(gpu->lock);
			if (!gpu->stopping) {
				gpu->write(STELA_GATE_POINTER, settings);
			}
			IOLockUnlock(gpu->lock);
			told = settings;
		}
		IOSleep(kPointerPoll);
	}
	OSSafeReleaseNULL(system);
	OSSafeReleaseNULL(trackpad);
	gpu->release();
}
