//! The guard expression language used by relay and circuit breaker control
//! logic in a [`PowerNet`].
//!
//! An [`Expr`] is a boolean expression tree evaluated against the live state
//! of the power network (and any external [`Signal::Input`]s pushed in by the
//! network's owner). Expressions are data, which keeps network descriptions
//! introspectable and, eventually, serialisable.
//!
//! [`PowerNet`]: super::net::PowerNet

use std::fmt::{self, Display, Formatter};

/// A boolean signal observable while evaluating a guard expression.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Signal {
    /// Whether the bus, source or transformer output with the given name is
    /// energised (has at least one potential origin).
    ElementPowered(&'static str),
    /// Whether the contactor with the given name currently closes.
    ContactorClosed(&'static str),
    /// Whether the circuit breaker with the given name currently conducts.
    BreakerClosed(&'static str),
    /// An external boolean pushed into the network by its owner each tick.
    Input(&'static str),
}

/// A boolean expression over [`Signal`]s.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Expr {
    Const(bool),
    Signal(Signal),
    All(Vec<Expr>),
    Any(Vec<Expr>),
    Not(Box<Expr>),
}

impl Expr {
    /// The expression which is always `value`.
    pub fn always(value: bool) -> Expr {
        Expr::Const(value)
    }

    /// The conjunction of the given expressions.
    pub fn all(expressions: impl IntoIterator<Item = Expr>) -> Expr {
        Expr::All(expressions.into_iter().collect())
    }

    /// The disjunction of the given expressions.
    pub fn any(expressions: impl IntoIterator<Item = Expr>) -> Expr {
        Expr::Any(expressions.into_iter().collect())
    }

    /// Logical AND of this and the other expression.
    pub fn and(self, other: Expr) -> Expr {
        match self {
            Expr::All(mut operands) => {
                operands.push(other);
                Expr::All(operands)
            }
            Expr::Const(true) => other,
            Expr::Const(false) => Expr::Const(false),
            left => Expr::All(vec![left, other]),
        }
    }

    /// Logical OR of this and the other expression.
    pub fn or(self, other: Expr) -> Expr {
        match self {
            Expr::Any(mut operands) => {
                operands.push(other);
                Expr::Any(operands)
            }
            Expr::Const(false) => other,
            Expr::Const(true) => Expr::Const(true),
            left => Expr::Any(vec![left, other]),
        }
    }
}

impl std::ops::Not for Expr {
    type Output = Expr;

    /// Negation of this expression.
    fn not(self) -> Expr {
        match self {
            Expr::Not(inner) => *inner,
            other => Expr::Not(Box::new(other)),
        }
    }
}

/// The bus, source or transformer output with the given name is energised.
pub fn element_powered(name: &'static str) -> Expr {
    Expr::Signal(Signal::ElementPowered(name))
}

/// Reference to a bus, source or transformer output in a network description,
/// used to build [`powered()`](NodeRef::powered) guard expressions.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct NodeRef {
    name: &'static str,
}

impl NodeRef {
    /// The referenced node is energised (has at least one potential origin).
    pub fn powered(self) -> Expr {
        element_powered(self.name)
    }

    /// The name of the referenced node.
    pub fn name(self) -> &'static str {
        self.name
    }
}

/// Names a bus in a guard expression: `bus("AC_1").powered()`.
pub fn bus(name: &'static str) -> NodeRef {
    NodeRef { name }
}

/// Names a source/generator in a guard expression: `source("ENG_GEN_1")
/// .powered()`.
pub fn source(name: &'static str) -> NodeRef {
    NodeRef { name }
}

/// Names a transformer in a guard expression; `powered()` observes the
/// transformer's output side.
pub fn transformer(name: &'static str) -> NodeRef {
    NodeRef { name }
}

/// The contactor with the given name currently closes.
pub fn contactor_closed(name: &'static str) -> Expr {
    Expr::Signal(Signal::ContactorClosed(name))
}

/// The circuit breaker with the given name currently conducts.
pub fn breaker_closed(name: &'static str) -> Expr {
    Expr::Signal(Signal::BreakerClosed(name))
}

/// The external boolean input with the given name.
pub fn input(name: &'static str) -> Expr {
    Expr::Signal(Signal::Input(name))
}

impl Display for Expr {
    fn fmt(&self, f: &mut Formatter<'_>) -> fmt::Result {
        match self {
            Expr::Const(value) => write!(f, "{value}"),
            Expr::Signal(signal) => match signal {
                Signal::ElementPowered(name) => write!(f, "powered({name})"),
                Signal::ContactorClosed(name) => write!(f, "contactor_closed({name})"),
                Signal::BreakerClosed(name) => write!(f, "breaker_closed({name})"),
                Signal::Input(name) => write!(f, "input({name})"),
            },
            Expr::All(operands) => write!(f, "all[{}]", join(operands, " && ")),
            Expr::Any(operands) => write!(f, "any[{}]", join(operands, " || ")),
            Expr::Not(operand) => write!(f, "!{operand}"),
        }
    }
}

fn join(expressions: &[Expr], separator: &str) -> String {
    expressions
        .iter()
        .map(ToString::to_string)
        .collect::<Vec<_>>()
        .join(separator)
}
