use zenoh_proto::{
    SessionError,
    exts::QoS,
    fields::Reliability,
    keyexpr,
    msgs::{Declare, DeclareBody, DeclareToken, NetworkBody, NetworkMessage, UndeclareToken},
};

use crate::{
    api::session::Session,
    config::ZSessionConfig,
    io::transport::ZTransportLinkTx,
};

/// Liveliness operations for a [`Session`].
pub struct Liveliness<'a, 'res, Config>
where
    Config: ZSessionConfig,
{
    session: &'a Session<'res, Config>,
}

impl<'a, 'res, Config> Liveliness<'a, 'res, Config>
where
    Config: ZSessionConfig,
{
    pub(crate) fn new(session: &'a Session<'res, Config>) -> Self {
        Self { session }
    }

    /// Prepares a liveliness token declaration for `ke`.
    pub fn declare_token<'b>(
        &self,
        ke: &'b keyexpr,
    ) -> LivelinessTokenBuilder<'a, 'b, 'res, Config> {
        LivelinessTokenBuilder::new(self.session, ke)
    }
}

/// Active liveliness token declared on a [`Session`].
pub struct LivelinessToken<'a, 'b, 'res, Config>
where
    Config: ZSessionConfig,
{
    id: u32,
    ke: &'b keyexpr,
    session: &'a Session<'res, Config>,
}

impl<'a, 'b, 'res, Config> LivelinessToken<'a, 'b, 'res, Config>
where
    Config: ZSessionConfig,
{
    /// Returns the token's key expression.
    pub fn keyexpr(&self) -> &keyexpr {
        self.ke
    }

    /// Undeclares this liveliness token on the connected Zenoh transport.
    pub async fn undeclare(self) -> core::result::Result<(), SessionError> {
        self.session.state().await.remove_token(self.id);

        let msg = Declare {
            body: DeclareBody::UndeclareToken(UndeclareToken {
                id: self.id,
                ..Default::default()
            }),
            ..Default::default()
        };

        self.session
            .driver
            .tx()
            .await
            .send(core::iter::once(NetworkMessage {
                reliability: Reliability::default(),
                qos: QoS::declare(),
                body: NetworkBody::Declare(msg),
            }))
            .await?;

        Ok(())
    }
}

/// Builder for declaring a [`LivelinessToken`].
#[must_use = "a liveliness token builder must be finished to declare the token"]
pub struct LivelinessTokenBuilder<'a, 'b, 'res, Config>
where
    Config: ZSessionConfig,
{
    session: &'a Session<'res, Config>,
    ke: &'b keyexpr,
}

impl<'a, 'b, 'res, Config> LivelinessTokenBuilder<'a, 'b, 'res, Config>
where
    Config: ZSessionConfig,
{
    pub(crate) fn new(session: &'a Session<'res, Config>, ke: &'b keyexpr) -> Self {
        Self { session, ke }
    }

    /// Replaces the key expression for this token declaration.
    pub fn keyexpr<'c>(self, ke: &'c keyexpr) -> LivelinessTokenBuilder<'a, 'c, 'res, Config> {
        LivelinessTokenBuilder {
            session: self.session,
            ke,
        }
    }

    /// Sends `DeclareToken` and registers the token for incoming `Interest` queries.
    pub async fn finish(
        self,
    ) -> core::result::Result<LivelinessToken<'a, 'b, 'res, Config>, SessionError> {
        let mut state = self.session.state().await;
        let id = state.next();
        state.insert_token(id, self.ke)?;

        let tx_keyexprs = self.session.tx_keyexprs().await;
        let msg = Declare {
            body: DeclareBody::DeclareToken(DeclareToken {
                id,
                wire_expr: tx_keyexprs.wire_expr(self.ke),
            }),
            ..Default::default()
        };

        if let Err(err) = self
            .session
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
            state.remove_token(id);
            return Err(err.into());
        }

        Ok(LivelinessToken {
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
    /// Returns the liveliness manager for declaring liveliness tokens.
    pub fn liveliness(&self) -> Liveliness<'_, 'res, Config> {
        Liveliness::new(self)
    }
}
