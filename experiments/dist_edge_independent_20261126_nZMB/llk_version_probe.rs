// 길이·CRC를 독립 변수로 고정한 뒤 이전 버전이 Magic에서 거부되는지 확인한다.
use limo_link::frame::{decode, encode, Frame, FrameError};

#[test]
fn llk4_roundtrip_and_no_version_downgrade() {
    let frame = Frame::Approve { issuer: 77, boot: 2, fault_epoch: 3, approval_epoch: 4, valid_ms: 500 };
    let bytes = encode(&frame);
    assert_eq!(&bytes[..4], b"LLK4");
    assert_eq!(decode(&bytes), Ok(frame));
    for magic in [b"LLK1", b"LLK2", b"LLK3"] {
        let mut legacy = bytes.clone();
        legacy[..4].copy_from_slice(magic);
        let end = legacy.len() - 4;
        let crc = limo_wire::crc32(&legacy[..end]).to_le_bytes();
        legacy[end..].copy_from_slice(&crc);
        assert!(matches!(decode(&legacy), Err(FrameError::Magic)));
    }
}
