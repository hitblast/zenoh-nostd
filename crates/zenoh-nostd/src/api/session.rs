use embassy_sync::{
    blocking_mutex::raw::NoopRawMutex,
    mutex::{Mutex, MutexGuard},
};
use static_cell::StaticCell;
use zenoh_proto::{
    CollectionError, Endpoint, SessionError, TransportLinkError,
    fields::{Mapping, WireExpr, ZenohIdProto},
    keyexpr,
};

use self::ke::{
    ResolvedKeyexpr, RxKeyExprRegistry, TxKeyExprRegistry, combine_keyexpr, to_keyexpr_string,
};

use crate::{
    api::callbacks::ZCallbacks,
    config::ZSessionConfig,
    io::{driver::Driver, transport::TransportLink},
    platform::ZLinkManager,
    resources::Resources,
};

mod run;

pub mod get;
pub mod ke;
pub mod liveliness;
pub mod r#pub;
pub mod put;
pub mod querier;
pub mod queryable;
pub mod sub;

#[cfg(not(feature = "alloc"))]
const MAX_TOKENS: usize = 8;
#[cfg(not(feature = "alloc"))]
const MAX_TOKEN_KEYEXPR_LEN: usize = 320;

#[cfg(feature = "alloc")]
type TokenMap = alloc::collections::BTreeMap<u32, alloc::string::String>;
#[cfg(not(feature = "alloc"))]
type TokenMap = heapless::FnvIndexMap<u32, heapless::String<MAX_TOKEN_KEYEXPR_LEN>, MAX_TOKENS>;

pub(crate) struct TokenRegistry {
    tokens: TokenMap,
}

impl TokenRegistry {
    pub(crate) fn new() -> Self {
        Self {
            tokens: TokenMap::new(),
        }
    }

    pub(crate) fn insert(&mut self, id: u32, ke: &keyexpr) -> Result<(), CollectionError> {
        #[cfg(feature = "alloc")]
        let stored = alloc::string::String::from(ke.as_str());
        #[cfg(not(feature = "alloc"))]
        let stored = heapless::String::try_from(ke.as_str())
            .map_err(|_| CollectionError::CollectionTooSmall)?;

        if self.tokens.contains_key(&id) {
            return Err(CollectionError::KeyAlreadyExists);
        }

        #[cfg(feature = "alloc")]
        {
            self.tokens.insert(id, stored);
            Ok(())
        }
        #[cfg(not(feature = "alloc"))]
        {
            self.tokens
                .insert(id, stored)
                .map_err(|_| CollectionError::CollectionIsFull)?;
            Ok(())
        }
    }

    pub(crate) fn remove(&mut self, id: u32) {
        self.tokens.remove(&id);
    }

    pub(crate) fn matching<'a>(
        &'a self,
        filter: Option<&'a keyexpr>,
    ) -> impl Iterator<Item = (u32, &'a str)> {
        self.tokens
            .iter()
            .filter(move |(_, ke)| {
                filter.is_none_or(|f| keyexpr::from_str_unchecked(ke.as_str()).intersects(f))
            })
            .map(|(id, ke)| (*id, ke.as_str()))
    }
}

pub(crate) struct SessionState<'res, Config>
where
    Config: ZSessionConfig + 'res,
{
    next: u32,
    sub_callbacks: Config::SubCallbacks<'res>,
    get_callbacks: Config::GetCallbacks<'res>,
    queryable_callbacks: Config::QueryableCallbacks<'res>,
    tokens: TokenRegistry,
    pub(crate) rx_keyexprs: RxKeyExprRegistry,
}

impl<'res, Config> SessionState<'res, Config>
where
    Config: ZSessionConfig,
{
    pub fn new() -> Self {
        Self {
            next: 0,
            sub_callbacks: Config::SubCallbacks::empty(),
            get_callbacks: Config::GetCallbacks::empty(),
            queryable_callbacks: Config::QueryableCallbacks::empty(),
            tokens: TokenRegistry::new(),
            rx_keyexprs: RxKeyExprRegistry::new(),
        }
    }

    pub(crate) fn next(&mut self) -> u32 {
        let next = self.next;
        self.next += 1;
        next
    }

    pub(crate) fn insert_token(&mut self, id: u32, ke: &keyexpr) -> Result<(), CollectionError> {
        self.tokens.insert(id, ke)
    }

    pub(crate) fn remove_token(&mut self, id: u32) {
        self.tokens.remove(id);
    }

    pub(crate) fn matching_tokens<'a>(
        &'a self,
        filter: Option<&'a keyexpr>,
    ) -> impl Iterator<Item = (u32, &'a str)> {
        self.tokens.matching(filter)
    }
}

pub struct Session<'res, Config>
where
    Config: ZSessionConfig,
{
    driver: Driver<'res, <Config::LinkManager as ZLinkManager>::Link<'res>, Config::Buff>,
    state: Mutex<NoopRawMutex, SessionState<'res, Config>>,
    tx_keyexprs: Mutex<NoopRawMutex, TxKeyExprRegistry>,
}

impl<'res, Config> Session<'res, Config>
where
    Config: ZSessionConfig,
{
    pub fn new(
        transport: &'res mut TransportLink<
            <Config::LinkManager as ZLinkManager>::Link<'res>,
            Config::Buff,
        >,
    ) -> Self {
        Self {
            driver: Driver::new(transport),
            state: Mutex::new(SessionState::new()),
            tx_keyexprs: Mutex::new(TxKeyExprRegistry::new()),
        }
    }

    pub(crate) async fn state(&self) -> MutexGuard<'_, NoopRawMutex, SessionState<'res, Config>> {
        self.state.lock().await
    }

    pub(crate) async fn tx_keyexprs(&self) -> MutexGuard<'_, NoopRawMutex, TxKeyExprRegistry> {
        self.tx_keyexprs.lock().await
    }

    pub(crate) async fn resolve_wire_expr<'a>(
        &self,
        rx_keyexprs: &'a RxKeyExprRegistry,
        we: &WireExpr<'a>,
    ) -> core::result::Result<ResolvedKeyexpr<'a>, SessionError> {
        if we.scope == 0 {
            return Ok(ResolvedKeyexpr::Borrowed(keyexpr::new(we.suffix)?));
        }

        match we.mapping {
            Mapping::Sender => {
                let prefix = rx_keyexprs
                    .get(we.scope)
                    .ok_or(CollectionError::KeyNotFound)?;
                if we.suffix.is_empty() {
                    Ok(ResolvedKeyexpr::Borrowed(prefix))
                } else {
                    Ok(ResolvedKeyexpr::Owned(combine_keyexpr(prefix, we.suffix)?))
                }
            }
            Mapping::Receiver => {
                let tx_keyexprs = self.tx_keyexprs().await;
                let prefix = tx_keyexprs
                    .get(we.scope)
                    .ok_or(CollectionError::KeyNotFound)?;
                if we.suffix.is_empty() {
                    Ok(ResolvedKeyexpr::Owned(to_keyexpr_string(prefix.as_str())?))
                } else {
                    Ok(ResolvedKeyexpr::Owned(combine_keyexpr(prefix, we.suffix)?))
                }
            }
        }
    }

    /// Returns this session's local Zenoh ID.
    pub fn zid(&self) -> ZenohIdProto {
        self.driver.mine_zid()
    }
}

/// Prepares a session using caller-provided resources and configuration.
///
/// Options are applied after the transport handshake and before the session's
/// driver is constructed. Each builder is consumed by `connect` or `listen`.
#[must_use = "a session builder must be connected or listened on"]
pub struct SessionBuilder<'res, Config: ZSessionConfig> {
    #[doc(hidden)]
    pub resources: &'res mut Resources<'res, Config>,
    #[doc(hidden)]
    pub config: &'res Config,
    #[doc(hidden)]
    pub ignore_invalid_sn: bool,
}

impl<'res, Config: ZSessionConfig> SessionBuilder<'res, Config> {
    pub fn new(resources: &'res mut Resources<'res, Config>, config: &'res Config) -> Self {
        Self {
            resources,
            config,
            ignore_invalid_sn: false,
        }
    }

    /// Disables validation of received transport frame sequence numbers.
    pub fn ignore_invalid_sn(mut self) -> Self {
        self.ignore_invalid_sn = true;
        self
    }

    /// Establishes an outgoing connection and creates the session.
    pub async fn connect(
        self,
        endpoint: Endpoint<'_>,
    ) -> core::result::Result<Session<'res, Config>, TransportLinkError> {
        self.try_connect(endpoint).await.map_err(|(_, err)| err)
    }

    /// Attempts to establish an outgoing connection, returning `self` on failure so callers can retry.
    pub async fn try_connect(
        self,
        endpoint: Endpoint<'_>,
    ) -> core::result::Result<Session<'res, Config>, (Self, TransportLinkError)> {
        let transport = match self
            .config
            .transports()
            .connect(endpoint, self.config.buff())
            .await
        {
            Ok(transport) => transport,
            Err(err) => return Err((self, err)),
        };
        Ok(self.finish(transport))
    }

    /// Accepts an incoming connection and creates the session.
    pub async fn listen(
        self,
        endpoint: Endpoint<'_>,
    ) -> core::result::Result<Session<'res, Config>, TransportLinkError> {
        self.try_listen(endpoint).await.map_err(|(_, err)| err)
    }

    /// Attempts to accept an incoming connection, returning `self` on failure so callers can retry.
    pub async fn try_listen(
        self,
        endpoint: Endpoint<'_>,
    ) -> core::result::Result<Session<'res, Config>, (Self, TransportLinkError)> {
        let transport = match self
            .config
            .transports()
            .listen(endpoint, self.config.buff())
            .await
        {
            Ok(transport) => transport,
            Err(err) => return Err((self, err)),
        };
        Ok(self.finish(transport))
    }

    fn finish(
        self,
        mut transport: TransportLink<
            <Config::LinkManager as ZLinkManager>::Link<'res>,
            Config::Buff,
        >,
    ) -> Session<'res, Config> {
        if self.ignore_invalid_sn {
            transport.transport_mut().rx.ignore_invalid_sn();
        }
        Session::new(self.resources.init(transport))
    }
}

/// Prepares a session whose configuration, resources, and session have static storage.
///
/// Usually created with `zenoh::session!`. Each builder is consumed by `connect`
/// or `listen`, which returns a shared reference to the initialized session.
/// Storage cannot be reused, including after a connection error or cancellation.
#[must_use = "a session builder must be connected or listened on"]
pub struct StaticSessionBuilder<Config: ZSessionConfig + 'static> {
    builder: SessionBuilder<'static, Config>,
    session: &'static StaticCell<Session<'static, Config>>,
}

impl<Config: ZSessionConfig + 'static> StaticSessionBuilder<Config> {
    /// Prepares a session using static resources, configuration, and an empty session cell.
    pub fn new(
        resources: &'static mut Resources<'static, Config>,
        config: &'static Config,
        session: &'static StaticCell<Session<'static, Config>>,
    ) -> Self {
        Self {
            builder: SessionBuilder::new(resources, config),
            session,
        }
    }

    /// Disables validation of received transport frame sequence numbers.
    pub fn ignore_invalid_sn(mut self) -> Self {
        self.builder = self.builder.ignore_invalid_sn();
        self
    }

    /// Establishes an outgoing connection and stores the session for the program's lifetime.
    pub async fn connect(
        self,
        endpoint: Endpoint<'_>,
    ) -> core::result::Result<&'static Session<'static, Config>, TransportLinkError> {
        self.try_connect(endpoint).await.map_err(|(_, err)| err)
    }

    /// Attempts to establish an outgoing connection, returning `self` on failure so callers can retry.
    pub async fn try_connect(
        self,
        endpoint: Endpoint<'_>,
    ) -> core::result::Result<&'static Session<'static, Config>, (Self, TransportLinkError)> {
        match self.builder.try_connect(endpoint).await {
            Ok(session) => Ok(self.session.init(session)),
            Err((builder, err)) => Err((
                Self {
                    builder,
                    session: self.session,
                },
                err,
            )),
        }
    }

    /// Accepts an incoming connection and stores the session for the program's lifetime.
    pub async fn listen(
        self,
        endpoint: Endpoint<'_>,
    ) -> core::result::Result<&'static Session<'static, Config>, TransportLinkError> {
        self.try_listen(endpoint).await.map_err(|(_, err)| err)
    }

    /// Attempts to accept an incoming connection, returning `self` on failure so callers can retry.
    pub async fn try_listen(
        self,
        endpoint: Endpoint<'_>,
    ) -> core::result::Result<&'static Session<'static, Config>, (Self, TransportLinkError)> {
        match self.builder.try_listen(endpoint).await {
            Ok(session) => Ok(self.session.init(session)),
            Err((builder, err)) => Err((
                Self {
                    builder,
                    session: self.session,
                },
                err,
            )),
        }
    }
}

#[macro_export]
macro_rules! __static_session {
    ($CONFIG:ty: $config:expr $(,)?) => {{
        static CONFIG: $crate::session::__StaticCell<$CONFIG> =
            $crate::session::__StaticCell::new();
        static RESOURCES: $crate::session::__StaticCell<
            $crate::session::Resources<'static, $CONFIG>,
        > = $crate::session::__StaticCell::new();
        static SESSION: $crate::session::__StaticCell<$crate::session::Session<'static, $CONFIG>> =
            $crate::session::__StaticCell::new();

        $crate::session::StaticSessionBuilder::new(
            RESOURCES.init_with($crate::session::Resources::default),
            CONFIG.init($config),
            &SESSION,
        )
    }};
}

/// Prepares a session builder.
///
/// The expression form uses local resources. Use the `static` form when the
/// session needs static storage. Static storage can be initialized only once per call site,
/// including when opening a session fails or is cancelled.
#[macro_export]
macro_rules! __session {
    (static $CONFIG:ty: $config:expr $(,)?) => {
        $crate::__static_session!($CONFIG: $config)
    };
    ($CONFIG:ty: $config:expr $(,)?) => {{
        $crate::session::SessionBuilder::<$CONFIG> {
            resources: &mut $crate::session::Resources::default(),
            config: &$config,
            ignore_invalid_sn: false,
        }
    }};
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn token_registry_tracks_and_filters_tokens() {
        let mut reg = TokenRegistry::new();
        let node_ke = keyexpr::new("@ros2_lv/0/abcd/0/0/NN/%/%/talker").unwrap();
        let pub_ke = keyexpr::new("@ros2_lv/0/abcd/0/1/MP/%/%/talker/%chatter").unwrap();

        reg.insert(0, node_ke).unwrap();
        reg.insert(1, pub_ke).unwrap();
        assert_eq!(
            reg.insert(1, pub_ke),
            Err(CollectionError::KeyAlreadyExists)
        );

        let all_lv = keyexpr::new("@ros2_lv/**").unwrap();
        assert_eq!(reg.matching(Some(all_lv)).count(), 2);
        assert_eq!(reg.matching(None).count(), 2);

        let only_nn = keyexpr::new("@ros2_lv/*/*/*/*/NN/**").unwrap();
        {
            let matched: heapless::Vec<_, 4> = reg.matching(Some(only_nn)).collect();
            assert_eq!(matched.as_slice(), &[(0, node_ke.as_str())]);
        }

        reg.remove(0);
        assert_eq!(reg.matching(Some(only_nn)).count(), 0);
        assert_eq!(reg.matching(None).count(), 1);
    }
}
