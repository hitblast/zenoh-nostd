use core::ops::Deref;

use zenoh_proto::{
    CollectionError, SessionError,
    exts::QoS,
    fields::{Mapping, Reliability, WireExpr},
    keyexpr,
    msgs::{Declare, DeclareBody, DeclareKeyExpr, NetworkBody, NetworkMessage, UndeclareKeyExpr},
};

use crate::{
    api::session::Session, config::ZSessionConfig, io::transport::ZTransportLinkTx,
};

#[cfg(not(feature = "alloc"))]
pub(crate) const MAX_KEYEXPR_LEN: usize = 320;
#[cfg(not(feature = "alloc"))]
const MAX_TX_KEYEXPRS: usize = 8;
#[cfg(not(feature = "alloc"))]
const MAX_RX_KEYEXPRS: usize = 16;

#[cfg(feature = "alloc")]
pub(crate) type KeyexprString = alloc::string::String;
#[cfg(not(feature = "alloc"))]
pub(crate) type KeyexprString = heapless::String<MAX_KEYEXPR_LEN>;

#[cfg(feature = "alloc")]
type TxKeyExprMap = alloc::collections::BTreeMap<u16, TxKeyExprEntry>;
#[cfg(not(feature = "alloc"))]
type TxKeyExprMap = heapless::FnvIndexMap<u16, TxKeyExprEntry, MAX_TX_KEYEXPRS>;

#[cfg(feature = "alloc")]
type RxKeyExprMap = alloc::collections::BTreeMap<u16, KeyexprString>;
#[cfg(not(feature = "alloc"))]
type RxKeyExprMap = heapless::FnvIndexMap<u16, KeyexprString, MAX_RX_KEYEXPRS>;

pub(crate) fn to_keyexpr_string(s: &str) -> core::result::Result<KeyexprString, CollectionError> {
    #[cfg(feature = "alloc")]
    {
        Ok(alloc::string::String::from(s))
    }
    #[cfg(not(feature = "alloc"))]
    {
        heapless::String::try_from(s).map_err(|_| CollectionError::CollectionTooSmall)
    }
}

pub(crate) fn combine_keyexpr(
    prefix: &keyexpr,
    suffix: &str,
) -> core::result::Result<KeyexprString, SessionError> {
    let mut combined = to_keyexpr_string(prefix.as_str())?;
    #[cfg(feature = "alloc")]
    combined.push_str(suffix);
    #[cfg(not(feature = "alloc"))]
    combined
        .push_str(suffix)
        .map_err(|_| CollectionError::CollectionTooSmall)?;

    keyexpr::new(combined.as_str())?;
    Ok(combined)
}

struct TxKeyExprEntry {
    ke: KeyexprString,
    ref_count: usize,
}

/// Tracks key expressions declared by the local session (`Mapping::Sender`).
pub(crate) struct TxKeyExprRegistry {
    next_id: u16,
    entries: TxKeyExprMap,
}

impl TxKeyExprRegistry {
    pub(crate) fn new() -> Self {
        Self {
            next_id: 1,
            entries: TxKeyExprMap::new(),
        }
    }

    fn allocate_id(&mut self) -> core::result::Result<u16, CollectionError> {
        for _ in 0..u16::MAX {
            let candidate = self.next_id;
            self.next_id = if self.next_id == u16::MAX {
                1
            } else {
                self.next_id + 1
            };
            // ID 0 is reserved by the Zenoh wire protocol for unscoped WireExprs.
            if candidate != 0 && !self.entries.contains_key(&candidate) {
                return Ok(candidate);
            }
        }
        Err(CollectionError::CollectionIsFull)
    }

    /// Registers `ke` or increments its reference count if already declared.
    /// Returns `(id, is_newly_declared)`.
    pub(crate) fn declare(
        &mut self,
        ke: &keyexpr,
    ) -> core::result::Result<(u16, bool), CollectionError> {
        if let Some((&id, entry)) = self
            .entries
            .iter_mut()
            .find(|(_, entry)| entry.ke.as_str() == ke.as_str())
        {
            entry.ref_count = entry.ref_count.saturating_add(1);
            return Ok((id, false));
        }

        let stored = to_keyexpr_string(ke.as_str())?;
        let id = self.allocate_id()?;
        let entry = TxKeyExprEntry {
            ke: stored,
            ref_count: 1,
        };

        #[cfg(feature = "alloc")]
        {
            self.entries.insert(id, entry);
            Ok((id, true))
        }
        #[cfg(not(feature = "alloc"))]
        {
            self.entries
                .insert(id, entry)
                .map_err(|_| CollectionError::CollectionIsFull)?;
            Ok((id, true))
        }
    }

    /// Decrements the reference count for `id`. Returns `true` if `id` was removed
    /// and an `UndeclareKeyExpr` message should be sent.
    pub(crate) fn undeclare(&mut self, id: u16) -> bool {
        let should_remove = match self.entries.get_mut(&id) {
            Some(entry) => {
                entry.ref_count = entry.ref_count.saturating_sub(1);
                entry.ref_count == 0
            }
            None => false,
        };

        if should_remove {
            self.entries.remove(&id);
        }

        should_remove
    }

    pub(crate) fn get(&self, id: u16) -> Option<&keyexpr> {
        self.entries
            .get(&id)
            .map(|entry| keyexpr::from_str_unchecked(entry.ke.as_str()))
    }

    /// Builds the most compact `WireExpr` for `ke` using currently declared TX keyexprs.
    pub(crate) fn wire_expr<'a>(&self, ke: &'a keyexpr) -> WireExpr<'a> {
        let target = ke.as_str();
        let mut best: Option<(u16, usize)> = None;

        for (&id, entry) in self.entries.iter() {
            let prefix = entry.ke.as_str();
            if prefix == target {
                return WireExpr {
                    scope: id,
                    mapping: Mapping::Sender,
                    suffix: "",
                };
            }

            if target.starts_with(prefix)
                && target.as_bytes().get(prefix.len()) == Some(&b'/')
                && best.is_none_or(|(_, best_len)| prefix.len() > best_len)
            {
                best = Some((id, prefix.len()));
            }
        }

        if let Some((scope, prefix_len)) = best {
            WireExpr {
                scope,
                mapping: Mapping::Sender,
                suffix: &target[prefix_len..],
            }
        } else {
            WireExpr::from(ke)
        }
    }

    pub(crate) fn matching<'a>(
        &'a self,
        filter: Option<&'a keyexpr>,
    ) -> impl Iterator<Item = (u16, &'a str)> {
        self.entries
            .iter()
            .filter(move |(_, entry)| {
                filter.is_none_or(|f| keyexpr::from_str_unchecked(entry.ke.as_str()).intersects(f))
            })
            .map(|(id, entry)| (*id, entry.ke.as_str()))
    }
}

/// Tracks key expressions declared by the remote peer (`Mapping::Sender` on RX).
pub(crate) struct RxKeyExprRegistry {
    entries: RxKeyExprMap,
}

impl RxKeyExprRegistry {
    pub(crate) fn new() -> Self {
        Self {
            entries: RxKeyExprMap::new(),
        }
    }

    pub(crate) fn insert(
        &mut self,
        id: u16,
        ke: KeyexprString,
    ) -> core::result::Result<(), CollectionError> {
        #[cfg(feature = "alloc")]
        {
            self.entries.insert(id, ke);
            Ok(())
        }
        #[cfg(not(feature = "alloc"))]
        {
            self.entries
                .insert(id, ke)
                .map_err(|_| CollectionError::CollectionIsFull)?;
            Ok(())
        }
    }

    pub(crate) fn remove(&mut self, id: u16) {
        self.entries.remove(&id);
    }

    pub(crate) fn get(&self, id: u16) -> Option<&keyexpr> {
        self.entries
            .get(&id)
            .map(|s| keyexpr::from_str_unchecked(s.as_str()))
    }
}

#[allow(clippy::large_enum_variant)]
pub(crate) enum ResolvedKeyexpr<'a> {
    Borrowed(&'a keyexpr),
    Owned(KeyexprString),
}

impl<'a> ResolvedKeyexpr<'a> {
    pub(crate) fn as_keyexpr(&self) -> &keyexpr {
        match self {
            Self::Borrowed(ke) => ke,
            Self::Owned(s) => keyexpr::from_str_unchecked(s.as_str()),
        }
    }

    pub(crate) fn into_owned(self) -> core::result::Result<KeyexprString, CollectionError> {
        match self {
            Self::Borrowed(ke) => to_keyexpr_string(ke.as_str()),
            Self::Owned(s) => Ok(s),
        }
    }
}

/// Active declared key expression on a [`Session`].
pub struct KeyExpr<'a, 'b, 'res, Config>
where
    Config: ZSessionConfig,
{
    id: u16,
    ke: &'b keyexpr,
    session: &'a Session<'res, Config>,
}

impl<'a, 'b, 'res, Config> KeyExpr<'a, 'b, 'res, Config>
where
    Config: ZSessionConfig,
{
    /// Returns the numeric wire key expression ID assigned to this declaration.
    pub fn id(&self) -> u16 {
        self.id
    }

    /// Returns the underlying key expression.
    pub fn keyexpr(&self) -> &keyexpr {
        self.ke
    }

    /// Undeclares this key expression on the connected Zenoh transport.
    pub async fn undeclare(self) -> core::result::Result<(), SessionError> {
        self.session.undeclare_tx_keyexpr(self.id).await
    }
}

impl<Config> Deref for KeyExpr<'_, '_, '_, Config>
where
    Config: ZSessionConfig,
{
    type Target = keyexpr;

    fn deref(&self) -> &Self::Target {
        self.ke
    }
}

impl<Config> AsRef<keyexpr> for KeyExpr<'_, '_, '_, Config>
where
    Config: ZSessionConfig,
{
    fn as_ref(&self) -> &keyexpr {
        self.ke
    }
}

/// Builder for declaring a [`KeyExpr`].
#[must_use = "a keyexpr builder must be finished to declare the keyexpr"]
pub struct KeyExprBuilder<'a, 'b, 'res, Config>
where
    Config: ZSessionConfig,
{
    session: &'a Session<'res, Config>,
    ke: &'b keyexpr,
}

impl<'a, 'b, 'res, Config> KeyExprBuilder<'a, 'b, 'res, Config>
where
    Config: ZSessionConfig,
{
    pub(crate) fn new(session: &'a Session<'res, Config>, ke: &'b keyexpr) -> Self {
        Self { session, ke }
    }

    /// Replaces the key expression to declare.
    pub fn keyexpr<'c>(self, ke: &'c keyexpr) -> KeyExprBuilder<'a, 'c, 'res, Config> {
        KeyExprBuilder {
            session: self.session,
            ke,
        }
    }

    /// Sends `DeclareKeyExpr` if not already declared and returns a [`KeyExpr`] handle.
    pub async fn finish(self) -> core::result::Result<KeyExpr<'a, 'b, 'res, Config>, SessionError> {
        let mut tx_keyexprs = self.session.tx_keyexprs().await;
        let id = self
            .session
            .declare_tx_keyexpr_locked(&mut tx_keyexprs, self.ke)
            .await?;

        Ok(KeyExpr {
            id,
            ke: self.ke,
            session: self.session,
        })
    }
}

impl<'res, Config> Session<'res, Config>
where
    Config: ZSessionConfig,
{
    /// Prepares a key expression declaration on the session.
    pub fn declare_keyexpr<'b>(&self, ke: &'b keyexpr) -> KeyExprBuilder<'_, 'b, 'res, Config> {
        KeyExprBuilder::new(self, ke)
    }

    pub(crate) async fn declare_tx_keyexpr_locked(
        &self,
        tx_keyexprs: &mut TxKeyExprRegistry,
        ke: &keyexpr,
    ) -> core::result::Result<u16, SessionError> {
        let (id, is_new) = tx_keyexprs.declare(ke)?;
        if is_new {
            let msg = Declare {
                body: DeclareBody::DeclareKeyExpr(DeclareKeyExpr {
                    id,
                    wire_expr: WireExpr::from(ke),
                }),
                ..Default::default()
            };

            if let Err(err) = self
                .driver
                .tx()
                .await
                .send(core::iter::once(NetworkMessage {
                    reliability: Reliability::default(),
                    qos: QoS::declare(),
                    body: NetworkBody::Declare(msg),
                }))
                .await
            {
                tx_keyexprs.undeclare(id);
                return Err(err.into());
            }
        }

        Ok(id)
    }

    pub(crate) async fn try_declare_tx_keyexpr_locked(
        &self,
        tx_keyexprs: &mut TxKeyExprRegistry,
        ke: &keyexpr,
    ) -> core::result::Result<Option<u16>, SessionError> {
        match self.declare_tx_keyexpr_locked(tx_keyexprs, ke).await {
            Ok(id) => Ok(Some(id)),
            Err(SessionError::CollectionIsFull | SessionError::CollectionTooSmall) => {
                zenoh_proto::warn!(
                    "Could not declare keyexpr '{}' in local table, using unscoped WireExpr",
                    ke.as_str()
                );
                Ok(None)
            }
            Err(err) => Err(err),
        }
    }

    pub(crate) async fn undeclare_tx_keyexpr_locked(
        &self,
        tx_keyexprs: &mut TxKeyExprRegistry,
        id: u16,
    ) -> core::result::Result<(), SessionError> {
        if tx_keyexprs.undeclare(id) {
            let msg = Declare {
                body: DeclareBody::UndeclareKeyExpr(UndeclareKeyExpr { id }),
                ..Default::default()
            };

            self.driver
                .tx()
                .await
                .send(core::iter::once(NetworkMessage {
                    reliability: Reliability::default(),
                    qos: QoS::declare(),
                    body: NetworkBody::Declare(msg),
                }))
                .await?;
        }

        Ok(())
    }

    pub(crate) async fn undeclare_tx_keyexpr(
        &self,
        id: u16,
    ) -> core::result::Result<(), SessionError> {
        let mut tx_keyexprs = self.tx_keyexprs().await;
        self.undeclare_tx_keyexpr_locked(&mut tx_keyexprs, id).await
    }
}

#[cfg(test)]
mod tests {
    use core::cell::RefCell;

    use zenoh_proto::{
        Endpoint, LinkError,
        fields::Mapping,
        msgs::{Push, PushBody, Put},
    };
    use zenoh_sansio::{Transport, ZTransportRx};

    use super::*;
    use crate::{
        api::session::{
            get::FixedCapacityGetCallbacks, queryable::FixedCapacityQueryableCallbacks,
            sub::FixedCapacitySubCallbacks,
        },
        config::ZSessionConfig,
        io::{
            link::{ZLink, ZLinkInfo, ZLinkManager, ZLinkRx, ZLinkTx},
            transport::{TransportLink, TransportLinkManager},
        },
    };

    struct MockTx<'a>(&'a RefCell<heapless::Vec<u8, 2048>>);
    struct MockRx;

    impl ZLinkInfo for MockTx<'_> {
        fn mtu(&self) -> u16 {
            512
        }
        fn is_streamed(&self) -> bool {
            false
        }
    }

    impl ZLinkTx for MockTx<'_> {
        async fn write_all(&mut self, buffer: &[u8]) -> core::result::Result<(), LinkError> {
            self.0
                .borrow_mut()
                .extend_from_slice(buffer)
                .map_err(|_| LinkError::LinkTxFailed)
        }
    }

    impl ZLinkInfo for MockRx {
        fn mtu(&self) -> u16 {
            512
        }
        fn is_streamed(&self) -> bool {
            false
        }
    }

    impl ZLinkRx for MockRx {
        async fn read(&mut self, _buffer: &mut [u8]) -> core::result::Result<usize, LinkError> {
            Ok(0)
        }
        async fn read_exact(&mut self, _buffer: &mut [u8]) -> core::result::Result<(), LinkError> {
            Err(LinkError::LinkRxFailed)
        }
    }

    struct MockLink<'a>(&'a RefCell<heapless::Vec<u8, 2048>>);

    impl ZLinkInfo for MockLink<'_> {
        fn mtu(&self) -> u16 {
            512
        }
        fn is_streamed(&self) -> bool {
            false
        }
    }

    impl ZLinkTx for MockLink<'_> {
        async fn write_all(&mut self, buffer: &[u8]) -> core::result::Result<(), LinkError> {
            self.0
                .borrow_mut()
                .extend_from_slice(buffer)
                .map_err(|_| LinkError::LinkTxFailed)
        }
    }

    impl ZLinkRx for MockLink<'_> {
        async fn read(&mut self, _buffer: &mut [u8]) -> core::result::Result<usize, LinkError> {
            Ok(0)
        }
        async fn read_exact(&mut self, _buffer: &mut [u8]) -> core::result::Result<(), LinkError> {
            Err(LinkError::LinkRxFailed)
        }
    }

    impl ZLink for MockLink<'_> {
        type Tx<'a>
            = MockTx<'a>
        where
            Self: 'a;
        type Rx<'a>
            = MockRx
        where
            Self: 'a;

        fn split(&mut self) -> (Self::Tx<'_>, Self::Rx<'_>) {
            (MockTx(self.0), MockRx)
        }
    }

    struct MockLinkManager;

    impl ZLinkManager for MockLinkManager {
        type Link<'a>
            = MockLink<'a>
        where
            Self: 'a;

        async fn connect(&self, _endpoint: Endpoint<'_>) -> Result<Self::Link<'_>, LinkError> {
            Err(LinkError::CouldNotConnect)
        }
        async fn listen(&self, _endpoint: Endpoint<'_>) -> Result<Self::Link<'_>, LinkError> {
            Err(LinkError::CouldNotListen)
        }
    }

    struct MockConfig(TransportLinkManager<MockLinkManager>);

    impl ZSessionConfig for MockConfig {
        type Buff = [u8; 512];
        type LinkManager = MockLinkManager;
        type SubCallbacks<'res> = FixedCapacitySubCallbacks<'res, 4>;
        type GetCallbacks<'res> = FixedCapacityGetCallbacks<'res, 4>;
        type QueryableCallbacks<'res> = FixedCapacityQueryableCallbacks<'res, Self, 4>;

        fn transports(&self) -> &TransportLinkManager<Self::LinkManager> {
            &self.0
        }
        fn buff(&self) -> Self::Buff {
            [0u8; 512]
        }
    }

    #[test]
    fn tx_registry_refcounts_and_skips_zero_on_wrap() {
        let mut reg = TxKeyExprRegistry::new();
        let ke1 = keyexpr::new("demo/a").unwrap();
        let ke2 = keyexpr::new("demo/b").unwrap();

        assert_eq!(reg.declare(ke1), Ok((1, true)));
        assert_eq!(reg.declare(ke1), Ok((1, false)));
        assert_eq!(reg.declare(ke2), Ok((2, true)));

        // First undeclare only decrements ref_count.
        assert!(!reg.undeclare(1));
        assert_eq!(reg.get(1), Some(ke1));
        // Second undeclare removes entry.
        assert!(reg.undeclare(1));
        assert_eq!(reg.get(1), None);

        // Force wraparound past u16::MAX; ID 0 must be skipped and ID 2 skipped because active.
        reg.next_id = u16::MAX;
        assert_eq!(reg.declare(ke1), Ok((u16::MAX, true)));
        let ke3 = keyexpr::new("demo/c").unwrap();
        assert_eq!(reg.declare(ke3), Ok((1, true)));
        let ke4 = keyexpr::new("demo/d").unwrap();
        assert_eq!(reg.declare(ke4), Ok((3, true)));
    }

    #[test]
    fn tx_registry_wire_expr_exact_and_longest_prefix() {
        let mut reg = TxKeyExprRegistry::new();
        let root = keyexpr::new("demo").unwrap();
        let sub = keyexpr::new("demo/a").unwrap();
        let (root_id, _) = reg.declare(root).unwrap();
        let (sub_id, _) = reg.declare(sub).unwrap();

        assert_eq!(
            reg.wire_expr(sub),
            WireExpr {
                scope: sub_id,
                mapping: Mapping::Sender,
                suffix: "",
            }
        );

        let leaf = keyexpr::new("demo/a/b").unwrap();
        assert_eq!(
            reg.wire_expr(leaf),
            WireExpr {
                scope: sub_id,
                mapping: Mapping::Sender,
                suffix: "/b",
            }
        );

        let sibling = keyexpr::new("demo/c").unwrap();
        assert_eq!(
            reg.wire_expr(sibling),
            WireExpr {
                scope: root_id,
                mapping: Mapping::Sender,
                suffix: "/c",
            }
        );

        // Non-chunk boundary ("demo2") must not match "demo".
        let unrelated = keyexpr::new("demo2").unwrap();
        assert_eq!(
            reg.wire_expr(unrelated),
            WireExpr {
                scope: 0,
                mapping: Mapping::Sender,
                suffix: "demo2",
            }
        );
    }

    #[test]
    fn rx_registry_updates_and_session_resolves_both_mappings() {
        let sent = RefCell::new(heapless::Vec::<u8, 2048>::new());
        let transport = Transport::builder([0u8; 512]).codec();
        let mut link = TransportLink::new(MockLink(&sent), transport);
        let session = Session::<MockConfig>::new(&mut link);

        embassy_futures::block_on(async {
            let local_ke = keyexpr::new("0/chatter/std_msgs::msg::dds_::String_/RIHS01_test")
                .unwrap();
            let declared = session.declare_keyexpr(local_ke).finish().await.unwrap();
            assert_eq!(declared.id(), 1);
            assert_eq!(declared.keyexpr(), local_ke);

            // Populate RX registry with remote keyexpr ID 7.
            let mut state = session.state().await;
            let remote_ke = keyexpr::new("remote/topic").unwrap();
            state
                .rx_keyexprs
                .insert(7, to_keyexpr_string(remote_ke.as_str()).unwrap())
                .unwrap();

            // Sender mapping resolves against RX registry.
            let sender_we = WireExpr {
                scope: 7,
                mapping: Mapping::Sender,
                suffix: "",
            };
            assert_eq!(
                session
                    .resolve_wire_expr(&state.rx_keyexprs, &sender_we)
                    .await
                    .unwrap()
                    .as_keyexpr(),
                remote_ke
            );

            // Sender mapping with suffix concatenates and validates.
            let sender_suffix_we = WireExpr {
                scope: 7,
                mapping: Mapping::Sender,
                suffix: "/sub",
            };
            assert_eq!(
                session
                    .resolve_wire_expr(&state.rx_keyexprs, &sender_suffix_we)
                    .await
                    .unwrap()
                    .as_keyexpr(),
                keyexpr::new("remote/topic/sub").unwrap()
            );

            // Receiver mapping resolves against TX registry.
            let receiver_we = WireExpr {
                scope: declared.id(),
                mapping: Mapping::Receiver,
                suffix: "",
            };
            assert_eq!(
                session
                    .resolve_wire_expr(&state.rx_keyexprs, &receiver_we)
                    .await
                    .unwrap()
                    .as_keyexpr(),
                local_ke
            );

            // Unknown ID yields KeyNotFound.
            let missing_we = WireExpr {
                scope: 99,
                mapping: Mapping::Sender,
                suffix: "",
            };
            assert!(
                session
                    .resolve_wire_expr(&state.rx_keyexprs, &missing_we)
                    .await
                    .is_err()
            );
            drop(state);

            declared.undeclare().await.unwrap();
        });
    }

    #[test]
    fn publisher_auto_declares_and_compresses_put_wire_expr() {
        let sent = RefCell::new(heapless::Vec::<u8, 2048>::new());
        let transport = Transport::builder([0u8; 512]).codec();
        let mut link = TransportLink::new(MockLink(&sent), transport);
        let session = Session::<MockConfig>::new(&mut link);

        let topic_ke = keyexpr::new(
            "0/chatter/std_msgs::msg::dds_::String_/RIHS01_df668c740482bbd48fb39d76a70dfd4bd59db1288021743503259e948f6b1a18",
        )
        .unwrap();

        let (pub_ke_id, split1, split2) = embassy_futures::block_on(async {
            let publisher = session.declare_publisher(topic_ke).finish().await.unwrap();
            let id = publisher.keyexpr_id().unwrap();
            let after_declare = sent.borrow().len();

            publisher.put(b"hi").finish().await.unwrap();
            let after_put = sent.borrow().len();

            publisher.undeclare().await.unwrap();
            (id, after_declare, after_put)
        });

        assert_eq!(pub_ke_id, 1);

        let bytes = sent.borrow();
        let mut peer_rx = Transport::builder([0u8; 512]).codec().rx;

        // 1. Frame from declare_publisher -> DeclareKeyExpr with full keyexpr.
        peer_rx.decode(&bytes[..split1], false).unwrap();
        let mut msgs1 = peer_rx.flush();
        let msg1 = msgs1.next().unwrap().0;
        assert_eq!(
            msg1.body,
            NetworkBody::Declare(Declare {
                body: DeclareBody::DeclareKeyExpr(DeclareKeyExpr {
                    id: 1,
                    wire_expr: WireExpr::from(topic_ke),
                }),
                ..Default::default()
            })
        );
        assert!(msgs1.next().is_none());
        drop(msgs1);

        // 2. Frame from publisher.put -> Push with scope=1, suffix="" (no 111-byte keyexpr!).
        peer_rx.decode(&bytes[split1..split2], false).unwrap();
        let mut msgs2 = peer_rx.flush();
        let msg2 = msgs2.next().unwrap().0;
        assert_eq!(
            msg2.body,
            NetworkBody::Push(Push {
                wire_expr: WireExpr {
                    scope: 1,
                    mapping: Mapping::Sender,
                    suffix: "",
                },
                payload: PushBody::Put(Put {
                    payload: b"hi",
                    ..Default::default()
                }),
                ..Default::default()
            })
        );
        assert!(msgs2.next().is_none());
        drop(msgs2);

        // 3. Frame from publisher.undeclare -> UndeclareKeyExpr(1).
        peer_rx.decode(&bytes[split2..], false).unwrap();
        let mut msgs3 = peer_rx.flush();
        let msg3 = msgs3.next().unwrap().0;
        assert_eq!(
            msg3.body,
            NetworkBody::Declare(Declare {
                body: DeclareBody::UndeclareKeyExpr(UndeclareKeyExpr { id: 1 }),
                ..Default::default()
            })
        );
        assert!(msgs3.next().is_none());
    }

    #[test]
    fn shared_keyexpr_refcount_and_capacity_fallback() {
        let sent = RefCell::new(heapless::Vec::<u8, 2048>::new());
        let transport = Transport::builder([0u8; 512]).codec();
        let mut link = TransportLink::new(MockLink(&sent), transport);
        let session = Session::<MockConfig>::new(&mut link);

        embassy_futures::block_on(async {
            let shared_ke = keyexpr::new("demo/shared").unwrap();
            let declared = session.declare_keyexpr(shared_ke).finish().await.unwrap();
            let after_ke = sent.borrow().len();

            // Publisher on the same keyexpr reuses ID 1 without sending another DeclareKeyExpr.
            let publisher = session.declare_publisher(shared_ke).finish().await.unwrap();
            assert_eq!(publisher.keyexpr_id(), Some(declared.id()));
            assert_eq!(sent.borrow().len(), after_ke);

            // Undeclaring the publisher must NOT send UndeclareKeyExpr while `declared` holds a ref.
            publisher.undeclare().await.unwrap();
            assert_eq!(sent.borrow().len(), after_ke);

            // Undeclaring `declared` drops refcount to 0 and sends UndeclareKeyExpr.
            declared.undeclare().await.unwrap();
            assert!(sent.borrow().len() > after_ke);
        });

        // Verify graceful fallback on Publisher when no_std TX table is full.
        #[cfg(not(feature = "alloc"))]
        {
            sent.borrow_mut().clear();
            let transport = Transport::builder([0u8; 512]).codec();
            let mut link = TransportLink::new(MockLink(&sent), transport);
            let session = Session::<MockConfig>::new(&mut link);

            embassy_futures::block_on(async {
                let mut handles = heapless::Vec::<_, MAX_TX_KEYEXPRS>::new();
                let keys = [
                    "k/0", "k/1", "k/2", "k/3", "k/4", "k/5", "k/6", "k/7",
                ];
                for k in keys {
                    handles
                        .push(
                            session
                                .declare_keyexpr(keyexpr::new(k).unwrap())
                                .finish()
                                .await
                                .unwrap(),
                        )
                        .ok()
                        .unwrap();
                }

                // Explicit declare_keyexpr fails when full on a new keyexpr.
                let extra = keyexpr::new("k/8").unwrap();
                assert_eq!(
                    session.declare_keyexpr(extra).finish().await.err(),
                    Some(SessionError::CollectionIsFull)
                );

                // Re-declaring an already-registered keyexpr succeeds even when full.
                let dup = session
                    .declare_keyexpr(keyexpr::new("k/0").unwrap())
                    .finish()
                    .await
                    .unwrap();
                assert_eq!(dup.id(), 1);
                dup.undeclare().await.unwrap();

                // Publisher gracefully falls back to unscoped when full.
                let fallback_pub = session.declare_publisher(extra).finish().await.unwrap();
                assert_eq!(fallback_pub.keyexpr_id(), None);
                fallback_pub.put(b"ok").finish().await.unwrap();
                fallback_pub.undeclare().await.unwrap();

                for h in handles {
                    h.undeclare().await.unwrap();
                }
            });
        }
    }
}
