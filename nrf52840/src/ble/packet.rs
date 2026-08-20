//! Encodes and decodes for low-level BLE packets

/// The 251 bytes remaining after the four-byte common extended advertising header
const MAX_PAYLOAD_DATA_LENGTH: usize = 251;
/// The largest service payload fitting after a 128-bit UUID in one Advertising Data element
pub const MAX_BEACON_PAYLOAD_LENGTH: usize = 233;

/// An aligned raw BLE packet, compatible with EasyDMA
#[repr(C, align(4))]
#[derive(Debug, Clone, Copy)]
pub struct RawPacket {
    /// The physical channel header encoded as `0bRTC0_PPPP`
    pdu_header: u8,
    /// The number of bytes used in `data` encoded as `0bLLLL_LLLL`
    len: u8,
    /// Packet data followed by unused EasyDMA storage
    data: [u8; u8::MAX as usize],
}
impl RawPacket {
    /// Creates empty packet storage
    pub const fn empty() -> Self {
        Self { pdu_header: 0, len: 0, data: [0; u8::MAX as usize] }
    }

    /// Creates a packet from its physical channel header and data bytes
    fn new(pdu_header: u8, data: &[u8]) -> Self {
        let len: u8 = data.len().try_into().expect("BLE packet data exceeds 255 bytes");
        let mut packet = Self::empty();
        (packet.data.get_mut(..data.len()))
            .expect("validated packet data must fit in EasyDMA storage")
            .copy_from_slice(data);

        packet.pdu_header = pdu_header;
        packet.len = len;
        packet
    }

    /// The received physical channel header
    const fn pdu_header(&self) -> u8 {
        self.pdu_header
    }

    /// Packet data selected by `0bLLLL_LLLL`
    fn data(&self) -> &[u8] {
        self.data.get(..self.len as usize).expect("a u8 length cannot exceed packet storage")
    }
}

/// An encoded ADV_EXT_IND containing AdvA, ADI, and AuxPtr
#[repr(C, align(4))]
#[derive(Debug, Clone, Copy)]
pub struct AdvExtInd {
    /// The advertising physical channel header encoded as `0bRTC0_PPPP`
    header: u8,
    /// The 13-byte PDU payload length encoded as `0b0000_1101`
    len: u8,
    /// AdvMode M and extended-header length L encoded as `0bMMLL_LLLL`
    format: u8,
    /// Extended-header presences encoded as `0b0XSP_DCTA`
    flags: u8,
    /// AdvA encoded least-significant octet first as `[M5, M4, M3, M2, M1, M0]`
    mac: [u8; 6],
    /// Advertising set S and data identifier D encoded as `0bSSSS_DDDD_DDDD_DDDD`
    adi: [u8; 2],
    /// AuxPtr encoded as `[0bODCC_CCCC, 0bAAAA_AAAA, 0bPPPA_AAAA]`
    ptr: [u8; 3],
}
impl AdvExtInd {
    /// `0bMMLL_LLLL = 0b00_001100` selects AdvMode M = 0b00 and header length L = 12
    const FORMAT: u8 = 0b00_001100;
    /// `0b0XSP_DCTA = 0b0001_1001` selects AuxPtr P, ADI D, and AdvA A
    const FLAGS: u8 = 0b0001_1001;
    /// `0bPPPP = 0b0111` selects ADV_EXT_IND
    const PDU_TYPE: u8 = 0b0111;

    /// Encodes an extended discovery packet using 30 microsecond AuxOffset units and LE 1M where `mac` contains the MAC
    /// bytes in display order `[M0, M1, M2, M3, M4, M5]`, with M0 at the left of the human-readable address
    ///
    /// # Panics
    /// Panics if an identifier, channel, or offset exceeds its encoded field
    pub fn new(mac: [u8; 6], mac_is_random: bool, set_id: u8, data_id: u16, aux_channel: u8, offset_30us: u16) -> Self {
        // Ensure every high-level value fits its encoded field
        assert!(set_id <= 0x0f, "advertising set identifier exceeds 4 bits");
        assert!(data_id <= 0x0fff, "data identifier exceeds 12 bits");
        assert!(aux_channel <= 36, "invalid payload channel");
        assert!(matches!(offset_30us, 1..=0x1fff), "payload offset exceeds 13 bits");

        // Display-order `[M0, M1, M2, M3, M4, M5]` becomes on-air `[M5, M4, M3, M2, M1, M0]`
        let [m0, m1, m2, m3, m4, m5] = mac;
        let mac = [m5, m4, m3, m2, m1, m0];

        // `0bRTC0_PPPP = 0b0T00_0111` clears RxAdd R and ChSel C, carries address type T, and selects ADV_EXT_IND
        let address_type = (mac_is_random as u8) << 6;
        let header = address_type | Self::PDU_TYPE;

        // `0bSSSS_DDDD_DDDD_DDDD` combines advertising set S and data identifier D in little-endian byte order
        let adi = (((set_id as u16) << 12) | data_id).to_le_bytes();

        // `[0bODCC_CCCC, 0bAAAA_AAAA, 0bPPPA_AAAA]` uses O = 0 for 30 us, D = 0 for 51 to 500 ppm, channel C, offset A,
        // and P = 0b000 for LE 1M; the apparent A split comes from displaying bytes most-significant-bit first while
        // AuxOffset itself is little-endian
        let [offset_low, offset_high] = offset_30us.to_le_bytes();
        let ptr = [aux_channel, offset_low, offset_high & 0b0001_1111];

        Self { header, len: 13, format: Self::FORMAT, flags: Self::FLAGS, mac, adi, ptr }
    }

    /// Decodes the exact supported discovery layout
    pub fn from_binary(packet: RawPacket) -> Option<Self> {
        // `0bRTC0_PPPP` must contain P = 0b0111 for ADV_EXT_IND and zero in reserved fields R, C, and bit four while T
        // remains free to distinguish a public address from a random address
        let header = packet.pdu_header();
        let 0 = header & 0b1011_0000 else {
            return None;
        };
        let Self::PDU_TYPE = header & 0x0f else {
            return None;
        };

        // `[0b00_001100, 0b0001_1001, M5, M4, M3, M2, M1, M0, I0, I1, X0, X1, X2]` matches the supported format and
        // flags while splitting AdvA M, little-endian ADI I, and AuxPtr X
        let &[Self::FORMAT, Self::FLAGS, m5, m4, m3, m2, m1, m0, adi0, adi1, aux0, aux1, aux2] = packet.data() else {
            return None;
        };

        // Preserve the validated binary fields in their EasyDMA-compatible representation
        let decoded = Self {
            header,
            len: 13,
            format: Self::FORMAT,
            flags: Self::FLAGS,
            mac: [m5, m4, m3, m2, m1, m0],
            adi: [adi0, adi1],
            ptr: [aux0, aux1, aux2],
        };

        // Require AuxPtr channel C to be a data channel and offset A to identify a future LE 1M packet
        let 0..=36 = decoded.payload_channel() else {
            return None;
        };

        // Return the decoded packet
        Some(decoded)
    }

    /// Encodes the packet into raw EasyDMA storage
    pub fn into_binary(self) -> RawPacket {
        let [m5, m4, m3, m2, m1, m0] = self.mac;
        let [adi0, adi1] = self.adi;
        let [ptr0, ptr1, ptr2] = self.ptr;
        let data = [self.format, self.flags, m5, m4, m3, m2, m1, m0, adi0, adi1, ptr0, ptr1, ptr2];
        RawPacket::new(self.header, &data)
    }

    /// The advertiser MAC address in display order
    pub fn mac(&self) -> [u8; 6] {
        // On-air `[M5, M4, M3, M2, M1, M0]` becomes display-order `[M0, M1, M2, M3, M4, M5]`
        let [m5, m4, m3, m2, m1, m0] = self.mac;
        [m0, m1, m2, m3, m4, m5]
    }

    /// Whether TxAdd T in `0bRTC0_PPPP` identifies AdvA as a random device address
    pub const fn mac_is_random(&self) -> bool {
        self.header & 0b0100_0000 != 0
    }

    /// Advertising set S from ADI `0bSSSS_DDDD_DDDD_DDDD`
    pub const fn set_id(&self) -> u8 {
        (u16::from_le_bytes(self.adi) >> 12) as u8
    }

    /// Data identifier D from ADI `0bSSSS_DDDD_DDDD_DDDD`
    pub const fn data_id(&self) -> u16 {
        u16::from_le_bytes(self.adi) & 0x0fff
    }

    /// ADI `0bSSSS_DDDD_DDDD_DDDD` in little-endian byte order
    pub const fn adi(&self) -> [u8; 2] {
        self.adi
    }

    /// Channel C from AuxPtr byte `0bODCC_CCCC`
    pub const fn payload_channel(&self) -> u8 {
        let [channel_and_units, _, _] = self.ptr;
        channel_and_units & 0b0011_1111
    }

    /// Offset unit O from AuxPtr byte `0bODCC_CCCC` in microseconds
    pub const fn payload_offset_unit_us(&self) -> u32 {
        let [channel_and_units, _, _] = self.ptr;
        match channel_and_units & 0b1000_0000 {
            0 => 30,
            _ => 300,
        }
    }

    /// The advertised secondary packet offset in microseconds
    pub fn payload_offset_us(&self) -> Option<u32> {
        /// `0bPPP = 0b000` selects LE 1M
        const LE_1M_AUX_PHY: u8 = 0b000;

        // `[0bODCC_CCCC, 0bAAAA_AAAA, 0bPPPA_AAAA]` extracts unit O, offset A, and PHY P; the apparent A split comes
        // from displaying bytes most-significant-bit first while AuxOffset itself is little-endian
        let [_, offset_low, offset_high_and_phy] = self.ptr;
        let aux_phy = offset_high_and_phy >> 5;
        let offset_count = (offset_low as u16) | (offset_high_and_phy as u16 & 0b0001_1111) << 8;

        // Require P = 0b000 for LE 1M and nonzero A because zero means that no auxiliary packet follows
        let LE_1M_AUX_PHY = aux_phy else {
            return None;
        };
        let 1.. = offset_count else {
            return None;
        };

        // Multiplying offset A by the unit selected through O produces the start-of-packet offset
        let offset_unit_us = self.payload_offset_unit_us();
        (offset_count as u32).checked_mul(offset_unit_us)
    }
}

/// An encoded AUX_ADV_IND containing ADI and 128-bit UUID Service Data
#[repr(C, align(4))]
#[derive(Debug, Clone, Copy)]
pub struct AuxAdvInd {
    /// The advertising physical channel header encoded as `0bRTC0_PPPP`
    pdu_header: u8,
    /// The PDU payload length encoded as `0bLLLL_LLLL`
    len: u8,
    /// AdvMode M and extended-header length L encoded as `0bMMLL_LLLL`
    format: u8,
    /// Extended-header presences encoded as `0b0XSP_DCTA`
    flags: u8,
    /// Advertising set S and data identifier D encoded as `0bSSSS_DDDD_DDDD_DDDD`
    adi: [u8; 2],
    /// `[length, 0b0010_0001, UUID, payload...]` followed by unused EasyDMA storage
    data: [u8; MAX_PAYLOAD_DATA_LENGTH],
}
impl AuxAdvInd {
    /// `0bMMLL_LLLL = 0b00_000011` selects AdvMode M = 0b00 and header length L = 3
    const FORMAT: u8 = 0b00_000011;
    /// `0b0XSP_DCTA = 0b0000_1000` selects only ADI D
    const FLAGS: u8 = 0b0000_1000;
    /// `0bTTTT_TTTT = 0b0010_0001` selects Service Data with a 128-bit UUID
    const DATA_TYPE: u8 = 0x21;
    /// `0bPPPP = 0b0111` selects AUX_ADV_IND
    const PDU_TYPE: u8 = 0b0111;
    /// The number of bytes occupied by a 128-bit Service Data UUID
    const SERVICE_UUID_LENGTH: usize = 16;
    /// The number of bytes occupied by the Service Data type and UUID prefix
    const SERVICE_DATA_PREFIX_LEN: usize = 17;

    /// Encodes a payload packet containing one 128-bit UUID Service Data element
    ///
    /// # Panics
    /// Panics if an identifier or payload exceeds its encoded field
    pub fn new(set_id: u8, data_id: u16, service_uuid: u128, payload: &[u8]) -> Self {
        // Ensure every high-level value fits its encoded field
        assert!(set_id <= 0x0f, "advertising set identifier exceeds 4 bits");
        assert!(data_id <= 0x0fff, "data identifier exceeds 12 bits");
        assert!(payload.len() <= MAX_BEACON_PAYLOAD_LENGTH, "payload is too large");

        // `[0bLLLL_LLLL, 0bTTTT_TTTT, U0..U15, payload...]` uses L for type, UUID, and payload length, T = 0x21 for
        // 128-bit UUID Service Data, and little-endian U for the protocol UUID
        let mut data = [0; MAX_PAYLOAD_DATA_LENGTH];
        let [encoded_len, data_type, encoded_service_data @ ..] = &mut data;
        let element_len =
            payload.len().checked_add(Self::SERVICE_DATA_PREFIX_LEN).expect("payload length cannot overflow");
        *encoded_len = element_len.try_into().expect("Advertising Data element length must fit in one byte");
        *data_type = Self::DATA_TYPE;

        // Prefix the high-level service payload with its 128-bit UUID in BLE little-endian order
        let (encoded_uuid, encoded_payload) = encoded_service_data.split_at_mut(Self::SERVICE_UUID_LENGTH);
        encoded_uuid.copy_from_slice(&service_uuid.to_le_bytes());
        (encoded_payload.get_mut(..payload.len()))
            .expect("validated payload must fit in packet storage")
            .copy_from_slice(payload);

        // `0bSSSS_DDDD_DDDD_DDDD` combines advertising set S and data identifier D in little-endian byte order
        let adi = (((set_id as u16) << 12) | data_id).to_le_bytes();

        // Four fixed extended-header bytes plus encoded Advertising Data determine `0bLLLL_LLLL`
        let data_len = element_len.checked_add(1).expect("encoded payload length cannot overflow");
        let len_usize = data_len.checked_add(4).expect("payload packet length cannot overflow");
        let len = len_usize.try_into().expect("payload packet length must fit in one byte");
        Self { pdu_header: Self::PDU_TYPE, len, format: Self::FORMAT, flags: Self::FLAGS, adi, data }
    }

    /// Decodes the exact supported payload layout and matching ADI
    pub fn from_binary(packet: RawPacket, expected_adi: [u8; 2]) -> Option<Self> {
        // `0b0000_PPPP` must contain P = 0b0111 for AUX_ADV_IND and zero in every reserved header field
        let Self::PDU_TYPE = packet.pdu_header() else {
            return None;
        };

        // `[0b00_000011, 0b0000_1000, I0, I1, L, 0b0010_0001, U0..U15, payload...]` matches the supported format,
        // flags, and type while splitting little-endian ADI I and Service Data UUID U
        let [Self::FORMAT, Self::FLAGS, adi0, adi1, len, Self::DATA_TYPE, service_data @ ..] = packet.data() else {
            return None;
        };

        // Split the little-endian UUID from the payload and decode its fixed-width representation
        let (encoded_uuid, payload) = service_data.split_at_checked(Self::SERVICE_UUID_LENGTH)?;
        let encoded_uuid = encoded_uuid.try_into().ok()?;
        let 0..=MAX_BEACON_PAYLOAD_LENGTH = payload.len() else {
            return None;
        };

        // ADI I must identify the discovery packet and L must cover type T, UUID U, and the complete payload
        let adi = [*adi0, *adi1];
        if adi != expected_adi || *len as usize != payload.len().saturating_add(Self::SERVICE_DATA_PREFIX_LEN) {
            return None;
        }

        // Little-endian ADI `0bSSSS_DDDD_DDDD_DDDD` recovers advertising set S and data identifier D
        let adi = u16::from_le_bytes(expected_adi);
        let service_uuid = u128::from_le_bytes(encoded_uuid);
        Some(Self::new((adi >> 12) as u8, adi & 0x0fff, service_uuid, payload))
    }

    /// Encodes the packet into raw EasyDMA storage
    pub fn into_binary(self) -> RawPacket {
        // Create array and assign header fields
        let mut data = [0; u8::MAX as usize];
        let [format, flags, encoded_adi0, encoded_adi1, encoded_data @ ..] = &mut data;
        *format = self.format;
        *flags = self.flags;
        *encoded_adi0 = self.adi[0];
        *encoded_adi1 = self.adi[1];
        encoded_data.copy_from_slice(&self.data);

        // Validate length
        let used = data.get(..self.len as usize).expect("encoded packet length must fit in raw packet storage");
        RawPacket::new(self.pdu_header, used)
    }

    /// The decoded 128-bit Service Data UUID
    pub fn service_uuid(&self) -> u128 {
        let [_, _, encoded_service_data @ ..] = &self.data;
        let encoded_uuid =
            encoded_service_data.get(..Self::SERVICE_UUID_LENGTH).expect("encoded UUID must fit in packet storage");
        let encoded_uuid = encoded_uuid.try_into().expect("encoded UUID must contain exactly 16 bytes");
        u128::from_le_bytes(encoded_uuid)
    }

    /// The decoded Service Data payload without its protocol UUID
    pub fn payload(&self) -> &[u8] {
        // `[0bLLLL_LLLL, 0bTTTT_TTTT, U0..U15, payload...]` uses L minus type T and UUID U to select payload
        let [element_len, _, encoded_service_data @ ..] = &self.data;
        let encoded_payload = encoded_service_data.get(Self::SERVICE_UUID_LENGTH..).expect("encoded UUID must fit");
        let payload_len = (*element_len as usize).saturating_sub(Self::SERVICE_DATA_PREFIX_LEN);
        encoded_payload.get(..payload_len).expect("encoded payload length must fit in packet storage")
    }
}

/// A validated discovery packet and its calculated payload reception schedule
#[derive(Debug, Clone, Copy)]
pub struct PendingAuxAdvInd {
    /// The announced payload channel
    channel: u8,
    /// The timer comparison that enables payload reception
    rxen_us: u32,
    /// The timer comparison that aborts payload reception
    timeout_us: u32,
}
impl PendingAuxAdvInd {
    /// Builds the conservative payload reception window announced by a discovery packet
    pub fn new(advertising: AdvExtInd) -> Option<Self> {
        /// Preamble and access-address time before RADIO raises ADDRESS at LE 1M
        const ADDRESS_EVENT_DELAY_US: u32 = 40;
        /// Fast RADIO RX ramp-up time
        const RX_RAMP_UP_US: u32 = 40;
        /// Maximum on-air duration of a 255-byte LE 1M packet
        const MAX_PACKET_AIRTIME_US: u32 = 2_120;
        /// Worst-case 500 ppm advertiser plus conservative 50 ppm receiver accuracy
        const COMBINED_CLOCK_ACCURACY_PPM: u32 = 550;
        /// Active-clock jitter included in BLE window widening
        const ACTIVE_CLOCK_JITTER_US: u32 = 2;
        /// Parts per million represented as an integer divisor
        const PPM_DIVISOR: u32 = 1_000_000;

        // Widen both sides of the complete legal start window from AuxOffset through one Offset Unit
        let offset_us = advertising.payload_offset_us()?;
        let window_end_us = offset_us.checked_add(advertising.payload_offset_unit_us())?;
        let clock_drift_us = window_end_us.checked_mul(COMBINED_CLOCK_ACCURACY_PPM)?.div_ceil(PPM_DIVISOR);
        let window_widening_us = clock_drift_us.checked_add(ACTIVE_CLOCK_JITTER_US)?;

        // Start before the earliest widened boundary and allow a maximum packet after the latest widened boundary
        let advance_us = ADDRESS_EVENT_DELAY_US.checked_add(RX_RAMP_UP_US)?.checked_add(window_widening_us)?;
        let rxen_us = offset_us.checked_sub(advance_us)?;
        let timeout_us = window_end_us.checked_add(window_widening_us)?.checked_add(MAX_PACKET_AIRTIME_US)?;
        let channel = advertising.payload_channel();
        Some(Self { channel, rxen_us, timeout_us })
    }

    /// The announced payload channel
    pub fn channel(&self) -> u8 {
        self.channel
    }

    /// The timer comparison that enables payload reception
    pub fn rxen_us(&self) -> u32 {
        self.rxen_us
    }

    /// The timer comparison that aborts payload reception
    pub fn timeout_us(&self) -> u32 {
        self.timeout_us
    }
}
