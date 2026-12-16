use zenoh_proto::{exts::*, fields::*, msgs::*, *};

use crate::{
    api::{
        callbacks::{ZCallbacks, ZDynCallback},
        query::QueryableQuery,
        session::Session,
    },
    config::ZSessionConfig,
    io::transport::ZTransportLinkTx,
    session::{GetResponse, Sample},
};

impl<'res, Config> Session<'res, Config>
where
    Config: ZSessionConfig,
{
    pub async fn run(&self) -> core::result::Result<(), SessionError> {
        self.driver
            .run(&self.state, async |_, state, msg, _| {
                match msg.body {
                    NetworkBody::Push(Push {
                        wire_expr,
                        payload: PushBody::Put(Put { payload, .. }),
                        ..
                    }) => {
                        let resolved = self
                            .resolve_wire_expr(&state.rx_keyexprs, &wire_expr)
                            .await?;
                        let ke = resolved.as_keyexpr();
                        let sample = Sample::new(ke, payload);

                        for cb in state.sub_callbacks.intersects(ke) {
                            cb.call(&sample).await;
                        }
                    }
                    NetworkBody::Response(Response {
                        rid,
                        wire_expr,
                        payload,
                        ..
                    }) => {
                        let resolved = self
                            .resolve_wire_expr(&state.rx_keyexprs, &wire_expr)
                            .await?;
                        let ke = resolved.as_keyexpr();
                        let response = match payload {
                            ResponseBody::Reply(Reply {
                                payload: PushBody::Put(Put { payload, .. }),
                                ..
                            }) => GetResponse::Ok(Sample::new(ke, payload)),
                            ResponseBody::Err(Err { payload, .. }) => {
                                GetResponse::Err(Sample::new(ke, payload))
                            }
                        };

                        if let Some(cb) = state.get_callbacks.get(rid) {
                            cb.call(&response).await;
                        }
                    }
                    NetworkBody::ResponseFinal(ResponseFinal { rid, .. }) => {
                        state.get_callbacks.remove(rid)?;
                        // TODO: also close channels
                    }
                    NetworkBody::Request(Request {
                        id,
                        wire_expr,
                        payload:
                            RequestBody::Query(Query {
                                parameters, body, ..
                            }),
                        ..
                    }) => {
                        let resolved = self
                            .resolve_wire_expr(&state.rx_keyexprs, &wire_expr)
                            .await?;
                        let ke = resolved.as_keyexpr();
                        let query = QueryableQuery::new(
                            self,
                            id,
                            ke,
                            if parameters.is_empty() {
                                None
                            } else {
                                Some(parameters)
                            },
                            match body {
                                Some(Value { payload, .. }) => Some(payload),
                                None => None,
                            },
                        );

                        let count = state.queryable_callbacks.intersects(ke).count();
                        state.queryable_callbacks.set_counter(id, count)?;
                        for cb in state.queryable_callbacks.intersects(ke) {
                            cb.call(&query).await;
                        }
                    }
                    NetworkBody::Declare(Declare { body, .. }) => match body {
                        DeclareBody::DeclareKeyExpr(DeclareKeyExpr { id, wire_expr }) => {
                            if id == 0 {
                                zenoh_proto::warn!("Ignoring DeclareKeyExpr with reserved id 0");
                            } else {
                                let resolved = self
                                    .resolve_wire_expr(&state.rx_keyexprs, &wire_expr)
                                    .await?;
                                match resolved.into_owned() {
                                    Ok(ke_str) => {
                                        if let Err(err) = state.rx_keyexprs.insert(id, ke_str) {
                                            zenoh_proto::warn!(
                                                "Could not store remote keyexpr id {}: {}",
                                                id,
                                                err
                                            );
                                        }
                                    }
                                    Err(err) => {
                                        zenoh_proto::warn!(
                                            "Remote keyexpr id {} too long to store: {}",
                                            id,
                                            err
                                        );
                                    }
                                }
                            }
                        }
                        DeclareBody::UndeclareKeyExpr(UndeclareKeyExpr { id }) => {
                            state.rx_keyexprs.remove(id);
                        }
                        _ => {}
                    },
                    NetworkBody::Interest(Interest {
                        id,
                        mode,
                        inner:
                            InterestInner {
                                options, wire_expr, ..
                            },
                        ..
                    }) => {
                        let opts = InterestOptions { options };
                        if (opts.keyexprs() || opts.tokens())
                            && matches!(mode, InterestMode::Current | InterestMode::CurrentFuture)
                        {
                            let resolved_filter = match &wire_expr {
                                Some(we) if we.scope != 0 || !we.suffix.is_empty() => Some(
                                    self.resolve_wire_expr(&state.rx_keyexprs, we)
                                        .await?,
                                ),
                                _ => None,
                            };
                            let filter = resolved_filter.as_ref().map(|ke| ke.as_keyexpr());

                            if opts.keyexprs() {
                                let tx_keyexprs = self.tx_keyexprs().await;
                                let mut tx = self.driver.tx().await;
                                for (ke_id, ke_str) in tx_keyexprs.matching(filter) {
                                    let msg = Declare {
                                        id: Some(id),
                                        body: DeclareBody::DeclareKeyExpr(DeclareKeyExpr {
                                            id: ke_id,
                                            wire_expr: WireExpr::from(
                                                keyexpr::from_str_unchecked(ke_str),
                                            ),
                                        }),
                                        ..Default::default()
                                    };
                                    tx.send(core::iter::once(NetworkMessage {
                                        reliability: Reliability::default(),
                                        qos: QoS::declare(),
                                        body: NetworkBody::Declare(msg),
                                    }))
                                    .await?;
                                }
                            }

                            let mut tx = self.driver.tx().await;
                            if opts.tokens() {
                                for (token_id, token_ke) in state.matching_tokens(filter) {
                                    let msg = Declare {
                                        id: Some(id),
                                        body: DeclareBody::DeclareToken(DeclareToken {
                                            id: token_id,
                                            wire_expr: WireExpr::from(keyexpr::from_str_unchecked(
                                                token_ke,
                                            )),
                                        }),
                                        ..Default::default()
                                    };
                                    tx.send(core::iter::once(NetworkMessage {
                                        reliability: Reliability::default(),
                                        qos: QoS::declare(),
                                        body: NetworkBody::Declare(msg),
                                    }))
                                    .await?;
                                }
                            }

                            let final_msg = Declare {
                                id: Some(id),
                                body: DeclareBody::DeclareFinal(DeclareFinal {}),
                                ..Default::default()
                            };
                            tx.send(core::iter::once(NetworkMessage {
                                reliability: Reliability::default(),
                                qos: QoS::declare(),
                                body: NetworkBody::Declare(final_msg),
                            }))
                            .await?;
                        }
                    }
                    _ => {}
                }

                Ok::<(), SessionError>(())
            })
            .await
            .map_err(|e| e.flatten_map())
    }
}
