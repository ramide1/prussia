//! OSD configuration parameters (ps2sdk `osd_config.h`/`osd_config.c`,
//! Academic Free License 2.0): language, TV screen type, date/time
//! formats, timezone, SPDIF and daylight-saving flags, read and
//! written through the `GetOsdConfigParam`/`SetOsdConfigParam`
//! syscalls and their `2` variants.
//!
//! Deviation from upstream: the T10K (TOOL) branches (`IsT10K()`)
//! are not taken — domestic consoles never report T10K, and the
//! ROMVER read they need goes over IOP→EE DMA. Early-Japanese
//! (`version == 0`) handling mirrors upstream exactly.

use crate::syscall::{
    syscall1, syscall3, NR_GET_OSD_CONFIG_PARAM, NR_GET_OSD_CONFIG_PARAM2,
    NR_SET_OSD_CONFIG_PARAM, NR_SET_OSD_CONFIG_PARAM2,
};

/// Language codes (upstream `OSD_LANGUAGES`): 0 Japanese, 1 English,
/// 2 French, 3 Spanish, 4 German, 5 Italian, 6 Dutch, 7 Portuguese.
pub const LANGUAGE_JAPANESE: i32 = 0;
/// Language code: English.
pub const LANGUAGE_ENGLISH: i32 = 1;
/// Language code: French.
pub const LANGUAGE_FRENCH: i32 = 2;
/// Language code: Spanish.
pub const LANGUAGE_SPANISH: i32 = 3;
/// Language code: German.
pub const LANGUAGE_GERMAN: i32 = 4;
/// Language code: Italian.
pub const LANGUAGE_ITALIAN: i32 = 5;
/// Language code: Dutch.
pub const LANGUAGE_DUTCH: i32 = 6;
/// Language code: Portuguese.
pub const LANGUAGE_PORTUGUESE: i32 = 7;

/// TV screen type codes: 0 = 4:3, 1 = fullscreen, 2 = 16:9.
pub const TV_SCREEN_43: i32 = 0;
/// TV screen type code: fullscreen.
pub const TV_SCREEN_FULL: i32 = 1;
/// TV screen type code: 16:9.
pub const TV_SCREEN_169: i32 = 2;

/// Date format codes: 0 = YYYY/MM/DD, 1 = MM/DD/YYYY, 2 = DD/MM/YYYY.
pub const DATE_YYYYMMDD: i32 = 0;
/// Date format code: MM/DD/YYYY.
pub const DATE_MMDDYYYY: i32 = 1;
/// Date format code: DD/MM/YYYY.
pub const DATE_DDMMYYYY: i32 = 2;

/// Time format codes: 0 = 24-hour, 1 = 12-hour.
pub const TIME_24H: i32 = 0;
/// Time format code: 12-hour.
pub const TIME_12H: i32 = 1;

/// Main OSD parameter block (`ConfigParam`, one `u32` of bitfields).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ConfigParam {
    bits: u32,
}

impl ConfigParam {
    /// Wrap raw bitfield contents.
    pub const fn new(bits: u32) -> Self {
        Self { bits }
    }

    /// Raw bitfield contents.
    pub const fn bits(&self) -> u32 {
        self.bits
    }

    /// SPDIF mode bit: 0 = enabled, 1 = disabled.
    pub const fn spdif_mode(&self) -> u32 {
        self.bits & 1
    }

    /// Whether SPDIF audio output is enabled.
    pub const fn is_spdif_enabled(&self) -> bool {
        self.spdif_mode() == 0
    }

    /// TV screen type: 0 = 4:3, 1 = fullscreen, 2 = 16:9.
    pub const fn screen_type(&self) -> u32 {
        (self.bits >> 1) & 0x3
    }

    /// Video output: 0 = RGB (SCART), 1 = component.
    pub const fn video_output(&self) -> u32 {
        (self.bits >> 3) & 1
    }

    /// Early-kernel language bit: 0 = Japanese, 1 = English.
    pub const fn jap_language(&self) -> u32 {
        (self.bits >> 4) & 1
    }

    /// PlayStation 1 driver configuration byte.
    pub const fn ps1drv_config(&self) -> u32 {
        (self.bits >> 5) & 0xff
    }

    /// Parameter version: 0 = early kernels, 1 = OSD2, 2 = OSD2 with
    /// extended languages (`ConfigParam2.language` holds the truth).
    pub const fn version(&self) -> u32 {
        (self.bits >> 13) & 0x7
    }

    /// Language field (see the `LANGUAGE_*` codes).
    pub const fn language(&self) -> u32 {
        (self.bits >> 16) & 0x1f
    }

    /// Timezone offset in minutes from GMT (11-bit two's complement).
    pub const fn timezone_offset(&self) -> i32 {
        let raw = ((self.bits >> 21) & 0x7ff) as i32;
        if raw & 0x400 != 0 {
            raw - 0x800
        } else {
            raw
        }
    }

    /// Early-Japanese kernel (SCPH-10000/15000): `version == 0`.
    pub const fn is_early_jap(&self) -> bool {
        self.version() == 0
    }

    /// Set the SPDIF mode bit (0 = enabled, 1 = disabled).
    pub fn set_spdif_mode(&mut self, mode: u32) {
        self.bits = (self.bits & !1) | (mode & 1);
    }

    /// Enable or disable SPDIF audio output.
    pub fn set_spdif_enabled(&mut self, enabled: bool) {
        self.set_spdif_mode(!enabled as u32);
    }

    /// Set the TV screen type (0/1/2).
    pub fn set_screen_type(&mut self, screen_type: u32) {
        self.bits = (self.bits & !(0x3 << 1)) | ((screen_type & 0x3) << 1);
    }

    /// Set the video output (0 = RGB, 1 = component).
    pub fn set_video_output(&mut self, video_output: u32) {
        self.bits = (self.bits & !(1 << 3)) | ((video_output & 1) << 3);
    }

    /// Set the early-kernel language bit.
    pub fn set_jap_language(&mut self, jap_language: u32) {
        self.bits = (self.bits & !(1 << 4)) | ((jap_language & 1) << 4);
    }

    /// Set the PS1 driver configuration byte.
    pub fn set_ps1drv_config(&mut self, config: u32) {
        self.bits = (self.bits & !(0xff << 5)) | ((config & 0xff) << 5);
    }

    /// Set the parameter version field.
    pub fn set_version(&mut self, version: u32) {
        self.bits = (self.bits & !(0x7 << 13)) | ((version & 0x7) << 13);
    }

    /// Set the language field.
    pub fn set_language_field(&mut self, language: u32) {
        self.bits = (self.bits & !(0x1f << 16)) | ((language & 0x1f) << 16);
    }

    /// Set the timezone offset in minutes from GMT.
    pub fn set_timezone_offset(&mut self, minutes: i32) {
        let raw = (minutes as u32) & 0x7ff;
        self.bits = (self.bits & !(0x7ff << 21)) | (raw << 21);
    }
}

/// Extended OSD parameter block (`Config2Param`, 4 bytes; unsupported
/// on unpatched early kernels — do not call there).
///
/// Layout mirrors the C struct: byte 0 `format`, byte 1 bitfields
/// (bits 0..4 reserved, bit 4 daylight saving, bit 5 time format,
/// bits 6..8 date format), byte 2 `version`, byte 3 `language`.
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ConfigParam2 {
    raw: [u8; 4],
}

impl ConfigParam2 {
    /// Wrap raw contents.
    pub const fn new(raw: [u8; 4]) -> Self {
        Self { raw }
    }

    /// Raw contents.
    pub const fn raw(&self) -> [u8; 4] {
        self.raw
    }

    /// Format byte (first byte of the C struct).
    pub const fn format(&self) -> u8 {
        self.raw[0]
    }

    /// Daylight saving: 0 = standard time, 1 = daylight saving time.
    pub const fn daylight_saving(&self) -> u32 {
        ((self.raw[1] >> 4) & 1) as u32
    }

    /// Time format: 0 = 24-hour, 1 = 12-hour.
    pub const fn time_format(&self) -> u32 {
        ((self.raw[1] >> 5) & 1) as u32
    }

    /// Date format: 0 = YYYY/MM/DD, 1 = MM/DD/YYYY, 2 = DD/MM/YYYY.
    pub const fn date_format(&self) -> u32 {
        ((self.raw[1] >> 6) & 0x3) as u32
    }

    /// Extended version byte (2 when `ConfigParam.version == 2`).
    pub const fn version(&self) -> u8 {
        self.raw[2]
    }

    /// True language value when `ConfigParam.version == 2`.
    pub const fn language(&self) -> u8 {
        self.raw[3]
    }

    /// Set the format byte.
    pub fn set_format(&mut self, format: u8) {
        self.raw[0] = format;
    }

    /// Set daylight saving (0/1).
    pub fn set_daylight_saving(&mut self, daylight_saving: u32) {
        self.raw[1] = (self.raw[1] & !(1 << 4)) | (((daylight_saving & 1) as u8) << 4);
    }

    /// Set the time format (0/1).
    pub fn set_time_format(&mut self, time_format: u32) {
        self.raw[1] = (self.raw[1] & !(1 << 5)) | (((time_format & 1) as u8) << 5);
    }

    /// Set the date format (0/1/2).
    pub fn set_date_format(&mut self, date_format: u32) {
        self.raw[1] = (self.raw[1] & !(0x3 << 6)) | (((date_format & 0x3) as u8) << 6);
    }

    /// Set the extended version byte.
    pub fn set_version(&mut self, version: u8) {
        self.raw[2] = version;
    }

    /// Set the true language byte.
    pub fn set_language(&mut self, language: u8) {
        self.raw[3] = language;
    }
}

/// Read the main parameter block (`GetOsdConfigParam`).
pub fn get_config_param(param: &mut ConfigParam) {
    unsafe { syscall1(NR_GET_OSD_CONFIG_PARAM, param as *mut ConfigParam as i32) };
}

/// Write the main parameter block (`SetOsdConfigParam`); valid only
/// until the console is turned off or reset.
pub fn set_config_param(param: &ConfigParam) {
    unsafe { syscall1(NR_SET_OSD_CONFIG_PARAM, param as *const ConfigParam as i32) };
}

/// Read the extended parameter block (`GetOsdConfigParam2`, whole
/// struct at offset 0). Not supported on unpatched early kernels.
pub fn get_config_param2(param: &mut ConfigParam2) {
    unsafe {
        syscall3(
            NR_GET_OSD_CONFIG_PARAM2,
            param as *mut ConfigParam2 as i32,
            core::mem::size_of::<ConfigParam2>() as i32,
            0,
        )
    };
}

/// Write the extended parameter block (`SetOsdConfigParam2`, whole
/// struct at offset 0). Not supported on unpatched early kernels.
pub fn set_config_param2(param: &ConfigParam2) {
    unsafe {
        syscall3(
            NR_SET_OSD_CONFIG_PARAM2,
            param as *const ConfigParam2 as i32,
            core::mem::size_of::<ConfigParam2>() as i32,
            0,
        )
    };
}

fn param2() -> ConfigParam2 {
    let mut p = ConfigParam2::default();
    get_config_param2(&mut p);
    p
}

/// Current language code (`configGetLanguage`).
pub fn language() -> i32 {
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    if p.is_early_jap() {
        p.jap_language() as i32
    } else {
        p.language() as i32
    }
}

/// Set the console language (`configSetLanguage`); values outside
/// `LANGUAGE_JAPANESE..=LANGUAGE_PORTUGUESE` are ignored, as upstream.
pub fn set_language(language: i32) {
    if !(LANGUAGE_JAPANESE..=LANGUAGE_PORTUGUESE).contains(&language) {
        return;
    }
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    if p.is_early_jap() {
        p.set_jap_language(language as u32);
    } else {
        p.set_language_field(language as u32);
    }
    set_config_param(&p);
}

/// Current TV screen type (`configGetTvScreenType`).
pub fn tv_screen_type() -> i32 {
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    p.screen_type() as i32
}

/// Set the TV screen type (`configSetTvScreenType`); invalid values
/// are ignored, as upstream.
pub fn set_tv_screen_type(screen_type: i32) {
    if !(TV_SCREEN_43..=TV_SCREEN_169).contains(&screen_type) {
        return;
    }
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    p.set_screen_type(screen_type as u32);
    set_config_param(&p);
}

/// Current date format (`configGetDateFormat`); 0 on early kernels.
pub fn date_format() -> i32 {
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    if p.is_early_jap() {
        return DATE_YYYYMMDD;
    }
    param2().date_format() as i32
}

/// Set the date format (`configSetDateFormat`); invalid values and
/// early kernels are ignored, as upstream.
pub fn set_date_format(date_format: i32) {
    if !(DATE_YYYYMMDD..=DATE_DDMMYYYY).contains(&date_format) {
        return;
    }
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    if p.is_early_jap() {
        return;
    }
    let mut p2 = param2();
    p2.set_date_format(date_format as u32);
    set_config_param2(&p2);
}

/// Current time format (`configGetTimeFormat`); 0 on early kernels.
pub fn time_format() -> i32 {
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    if p.is_early_jap() {
        return TIME_24H;
    }
    param2().time_format() as i32
}

/// Set the time format (`configSetTimeFormat`); invalid values and
/// early kernels are ignored, as upstream.
pub fn set_time_format(time_format: i32) {
    if !(TIME_24H..=TIME_12H).contains(&time_format) {
        return;
    }
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    if p.is_early_jap() {
        return;
    }
    let mut p2 = param2();
    p2.set_time_format(time_format as u32);
    set_config_param2(&p2);
}

/// Timezone offset in minutes from GMT (`configGetTimezone`);
/// 540 (JST) on early-Japanese kernels.
pub fn timezone() -> i32 {
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    if p.is_early_jap() {
        540
    } else {
        p.timezone_offset()
    }
}

/// Set the timezone offset in minutes from GMT (`configSetTimezone`);
/// early kernels ignore the write, as upstream.
pub fn set_timezone(minutes: i32) {
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    if p.is_early_jap() {
        return;
    }
    p.set_timezone_offset(minutes);
    set_config_param(&p);
}

/// Whether SPDIF audio output is enabled (`configIsSpdifEnabled`).
pub fn is_spdif_enabled() -> bool {
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    p.is_spdif_enabled()
}

/// Enable or disable SPDIF audio output (`configSetSpdifEnabled`).
pub fn set_spdif_enabled(enabled: bool) {
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    p.set_spdif_enabled(enabled);
    set_config_param(&p);
}

/// Whether daylight saving time is in effect
/// (`configIsDaylightSavingEnabled`); false on early kernels.
pub fn is_daylight_saving_enabled() -> bool {
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    if p.is_early_jap() {
        return false;
    }
    param2().daylight_saving() != 0
}

/// Set daylight saving time (`configSetDaylightSavingEnabled`);
/// early kernels ignore the write, as upstream.
pub fn set_daylight_saving_enabled(enabled: bool) {
    let mut p = ConfigParam::default();
    get_config_param(&mut p);
    if p.is_early_jap() {
        return;
    }
    let mut p2 = param2();
    p2.set_daylight_saving(enabled as u32);
    set_config_param2(&p2);
}

/// RTC clock in `sceCdCLOCK` layout (all fields BCD after
/// `sceCdReadClock`, decimal between conversions).
#[repr(C)]
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OsdClock {
    /// Status flags.
    pub stat: u8,
    /// Seconds.
    pub second: u8,
    /// Minutes.
    pub minute: u8,
    /// Hours.
    pub hour: u8,
    /// Padding.
    pub pad: u8,
    /// Day of month.
    pub day: u8,
    /// Month.
    pub month: u8,
    /// Year (0..=99).
    pub year: u8,
}

const fn to_bcd(dec: u8) -> u8 {
    dec + (dec / 10) * 6
}

const fn from_bcd(bcd: u8) -> u8 {
    bcd - (bcd >> 4) * 6
}

/// Convert decimal fields to BCD (`converttobcd`).
pub fn clock_to_bcd(time: &mut OsdClock) {
    time.second = to_bcd(time.second);
    time.minute = to_bcd(time.minute);
    time.hour = to_bcd(time.hour);
    time.day = to_bcd(time.day);
    time.month = to_bcd(time.month);
    time.year = to_bcd(time.year);
}

/// Convert BCD fields to decimal (`convertfrombcd`).
pub fn clock_from_bcd(time: &mut OsdClock) {
    time.second = from_bcd(time.second);
    time.minute = from_bcd(time.minute);
    time.hour = from_bcd(time.hour);
    time.day = from_bcd(time.day);
    time.month = from_bcd(time.month);
    time.year = from_bcd(time.year);
}

const DAYS_IN_MONTHS: [u8; 12] = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];

fn days_in_months(time: &OsdClock) -> [u8; 12] {
    let mut d = DAYS_IN_MONTHS;
    if time.year & 3 == 0 {
        d[1] = 29;
    }
    d
}

fn add_date(time: &mut OsdClock) {
    let dim = days_in_months(time);
    time.day += 1;
    if time.day > dim[(time.month - 1) as usize] {
        time.day = 1;
        time.month += 1;
        if time.month == 13 {
            time.month = 1;
            time.year += 1;
            if time.year == 100 {
                time.year = 0;
            }
        }
    }
}

fn sub_date(time: &mut OsdClock) {
    let dim = days_in_months(time);
    time.day -= 1;
    if time.day == 0 {
        time.month -= 1;
        if time.month == 0 {
            time.month = 12;
            if time.year == 0 {
                time.year = 99;
            } else {
                time.year -= 1;
            }
        }
        time.day = dim[(time.month - 1) as usize];
    }
}

fn add_hour(time: &mut OsdClock) {
    time.hour += 1;
    if time.hour == 24 {
        add_date(time);
        time.hour = 0;
    }
}

fn sub_hour(time: &mut OsdClock) {
    if time.hour == 0 {
        sub_date(time);
        time.hour = 23;
    } else {
        time.hour -= 1;
    }
}

fn adjust_time(time: &mut OsdClock, mut offset: i32) {
    clock_from_bcd(time);
    offset += time.minute as i32;
    if offset >= 0 {
        while offset >= 60 {
            add_hour(time);
            offset -= 60;
        }
        time.minute = offset as u8;
    } else {
        while offset < 0 {
            sub_hour(time);
            offset += 60;
        }
        time.minute = offset as u8;
    }
    clock_to_bcd(time);
}

/// Convert an RTC clock from JST to GMT (`configConvertToGmtTime`,
/// fixed -540 minutes, as upstream).
pub fn convert_to_gmt_time(time: &mut OsdClock) {
    adjust_time(time, -540);
}

/// Convert an RTC clock from JST to local time
/// (`configConvertToLocalTime`: configured timezone plus DST hour).
pub fn convert_to_local_time(time: &mut OsdClock) {
    let dst = is_daylight_saving_enabled() as i32 * 60;
    adjust_time(time, timezone() - 540 + dst);
}
