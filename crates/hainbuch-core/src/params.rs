//! Parametric equation and global parameter engine for Hainbuch CAD.
//!
//! Supports named parameters (`Flansch_D = 110`), arithmetic expressions (`+`, `-`, `*`, `/`, `^`),
//! parentheses, unary signs, mathematical constants (`pi`), and functions (`sin`, `cos`, `tan`,
//! `asin`, `acos`, `atan`, `sqrt`, `abs`, `min`, `max`, `floor`, `ceil`, `round`) with full
//! topological dependency resolution and cycle detection.

use crate::FeatureId;
use serde::{Deserialize, Serialize};
use std::collections::{HashMap, HashSet};
use thiserror::Error;

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct GlobalParameter {
    pub name: String,
    pub expr: String,
    #[serde(default = "default_mm_unit")]
    pub unit: String,
    #[serde(default)]
    pub comment: String,
}

fn default_mm_unit() -> String {
    "mm".to_string()
}

impl GlobalParameter {
    pub fn new(name: impl Into<String>, expr: impl Into<String>) -> Self {
        Self {
            name: name.into(),
            expr: expr.into(),
            unit: "mm".to_string(),
            comment: String::new(),
        }
    }

    pub fn with_comment(
        name: impl Into<String>,
        expr: impl Into<String>,
        unit: impl Into<String>,
        comment: impl Into<String>,
    ) -> Self {
        Self {
            name: name.into(),
            expr: expr.into(),
            unit: unit.into(),
            comment: comment.into(),
        }
    }
}

/// Binds a numeric parameter field on a feature node to an equation expression.
///
/// Examples of supported `field` names:
/// - Solid features: `depth_mm`, `radius_mm`, `distance_mm`, `dist1_mm` / `distance_1_mm`,
///   `dist2_mm` / `distance_2_mm`, `diameter_mm`, `thickness_mm`, `bolt_circle_dia_mm`,
///   `hole_dia_mm`, `angle_deg` / `draft_angle_deg`, `offset_mm`, `height_mm`,
///   `spacing_x_mm`, `spacing_z_mm`, `x_mm`, `y_mm`, `counterbore_dia_mm`,
///   `counterbore_depth_mm`, `countersink_dia_mm`, `countersink_angle_deg`, `angle_v_deg`,
///   `nominal_dia_mm`, `pitch_mm`, `length_mm`, `width_mm`.
/// - Sketch dimensions (`Sketch` / `SketchOnFace`):
///   `circle_radius:<eid>`, `rect_w:<eid>`, `rect_h:<eid>`, `constraint:<cid>`, `offset_mm`.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct ParameterBinding {
    pub feature_id: FeatureId,
    pub field: String,
    pub expr: String,
}

#[derive(Debug, Error, Clone, PartialEq, Eq)]
pub enum ParamError {
    #[error("Leerer Ausdruck für Parameter '{0}'")]
    EmptyExpression(String),
    #[error("Syntaxfehler im Ausdruck '{expr}': {msg}")]
    Syntax { expr: String, msg: String },
    #[error("Unbekannter Parameter '{0}'")]
    UnknownIdentifier(String),
    #[error("Zyklische Parameterabhängigkeit erkannt: {0}")]
    Cycle(String),
    #[error("Division durch Null im Ausdruck '{0}'")]
    DivisionByZero(String),
    #[error("Ungültiger mathematischer Wert (NaN/Inf) in '{0}'")]
    NonFinite(String),
}

#[derive(Debug, Clone, PartialEq)]
enum Token {
    Number(f64),
    Ident(String),
    Plus,
    Minus,
    Star,
    Slash,
    Caret,
    LParen,
    RParen,
    Comma,
}

fn tokenize(expr: &str) -> Result<Vec<Token>, ParamError> {
    let mut tokens = Vec::new();
    let bytes = expr.as_bytes();
    let mut i = 0;
    while i < bytes.len() {
        let c = bytes[i] as char;
        if c.is_whitespace() {
            i += 1;
            continue;
        }
        if c.is_ascii_digit() || c == '.' {
            let start = i;
            let mut has_dot = c == '.';
            let mut has_exp = false;
            i += 1;
            while i < bytes.len() {
                let ch = bytes[i] as char;
                if ch.is_ascii_digit() {
                    i += 1;
                } else if ch == '.' && !has_dot && !has_exp {
                    has_dot = true;
                    i += 1;
                } else if (ch == 'e' || ch == 'E') && !has_exp && i > start {
                    has_exp = true;
                    i += 1;
                    if i < bytes.len() && (bytes[i] as char == '+' || bytes[i] as char == '-') {
                        i += 1;
                    }
                } else {
                    break;
                }
            }
            let num: f64 = expr[start..i].parse().map_err(|_| ParamError::Syntax {
                expr: expr.to_string(),
                msg: format!("Ungültige Zahl '{}'", &expr[start..i]),
            })?;
            tokens.push(Token::Number(num));
            continue;
        }
        if c.is_ascii_alphabetic() || c == '_' {
            let start = i;
            i += 1;
            while i < bytes.len() {
                let ch = bytes[i] as char;
                if ch.is_ascii_alphanumeric() || ch == '_' {
                    i += 1;
                } else {
                    break;
                }
            }
            tokens.push(Token::Ident(expr[start..i].to_string()));
            continue;
        }
        let tok = match c {
            '+' => Token::Plus,
            '-' => Token::Minus,
            '*' => Token::Star,
            '/' => Token::Slash,
            '^' => Token::Caret,
            '(' => Token::LParen,
            ')' => Token::RParen,
            ',' => Token::Comma,
            _ => {
                return Err(ParamError::Syntax {
                    expr: expr.to_string(),
                    msg: format!("Unerwartetes Zeichen '{c}'"),
                });
            }
        };
        tokens.push(tok);
        i += 1;
    }
    Ok(tokens)
}

/// Extract referenced parameter identifiers (excluding built-in constants and function names).
pub fn extract_identifiers(expr: &str) -> Result<Vec<String>, ParamError> {
    let tokens = tokenize(expr)?;
    let mut ids = Vec::new();
    for (idx, tok) in tokens.iter().enumerate() {
        if let Token::Ident(name) = tok {
            let is_call = matches!(tokens.get(idx + 1), Some(Token::LParen));
            if !is_call && !name.eq_ignore_ascii_case("pi") {
                ids.push(name.clone());
            }
        }
    }
    Ok(ids)
}

/// Maximum allowed nesting depth for parametric expressions to prevent stack overflow.
pub const MAX_EXPR_DEPTH: usize = 64;

struct Parser<'a> {
    expr: &'a str,
    tokens: Vec<Token>,
    pos: usize,
    depth: usize,
    env: &'a HashMap<String, f64>,
}

impl<'a> Parser<'a> {
    fn peek(&self) -> Option<&Token> {
        self.tokens.get(self.pos)
    }

    fn enter_depth(&mut self) -> Result<(), ParamError> {
        if self.depth >= MAX_EXPR_DEPTH {
            return Err(ParamError::Syntax {
                expr: self.expr.to_string(),
                msg: format!("Maximale Ausdruckstiefe ({MAX_EXPR_DEPTH}) ueberschritten"),
            });
        }
        self.depth += 1;
        Ok(())
    }

    fn exit_depth(&mut self) {
        self.depth = self.depth.saturating_sub(1);
    }

    fn parse_add_sub(&mut self) -> Result<f64, ParamError> {
        let mut lhs = self.parse_mul_div()?;
        loop {
            match self.peek() {
                Some(Token::Plus) => {
                    self.pos += 1;
                    lhs += self.parse_mul_div()?;
                }
                Some(Token::Minus) => {
                    self.pos += 1;
                    lhs -= self.parse_mul_div()?;
                }
                _ => break,
            }
        }
        Ok(lhs)
    }

    fn parse_mul_div(&mut self) -> Result<f64, ParamError> {
        let mut lhs = self.parse_unary()?;
        loop {
            match self.peek() {
                Some(Token::Star) => {
                    self.pos += 1;
                    lhs *= self.parse_unary()?;
                }
                Some(Token::Slash) => {
                    self.pos += 1;
                    let rhs = self.parse_unary()?;
                    if rhs.abs() < 1e-15 {
                        return Err(ParamError::DivisionByZero(self.expr.to_string()));
                    }
                    lhs /= rhs;
                }
                _ => break,
            }
        }
        Ok(lhs)
    }

    fn parse_unary(&mut self) -> Result<f64, ParamError> {
        match self.peek() {
            Some(Token::Plus) => {
                self.pos += 1;
                self.enter_depth()?;
                let res = self.parse_unary();
                self.exit_depth();
                res
            }
            Some(Token::Minus) => {
                self.pos += 1;
                self.enter_depth()?;
                let res = self.parse_unary();
                self.exit_depth();
                Ok(-res?)
            }
            _ => self.parse_power(),
        }
    }

    fn parse_power(&mut self) -> Result<f64, ParamError> {
        let base = self.parse_primary()?;
        if matches!(self.peek(), Some(Token::Caret)) {
            self.pos += 1;
            self.enter_depth()?;
            let exp_res = self.parse_unary();
            self.exit_depth();
            let exp = exp_res?;
            let res = base.powf(exp);
            if !res.is_finite() {
                return Err(ParamError::NonFinite(self.expr.to_string()));
            }
            Ok(res)
        } else {
            Ok(base)
        }
    }

    fn parse_primary(&mut self) -> Result<f64, ParamError> {
        match self.peek().cloned() {
            Some(Token::Number(n)) => {
                self.pos += 1;
                Ok(n)
            }
            Some(Token::LParen) => {
                self.pos += 1;
                self.enter_depth()?;
                let v = self.parse_add_sub();
                self.exit_depth();
                let v = v?;
                if !matches!(self.peek(), Some(Token::RParen)) {
                    return Err(ParamError::Syntax {
                        expr: self.expr.to_string(),
                        msg: "Schließende Klammer ')' fehlt".to_string(),
                    });
                }
                self.pos += 1;
                Ok(v)
            }
            Some(Token::Ident(name)) => {
                self.pos += 1;
                if matches!(self.peek(), Some(Token::LParen)) {
                    self.pos += 1;
                    self.enter_depth()?;
                    let mut args = Vec::new();
                    if !matches!(self.peek(), Some(Token::RParen)) {
                        loop {
                            match self.parse_add_sub() {
                                Ok(arg) => args.push(arg),
                                Err(e) => {
                                    self.exit_depth();
                                    return Err(e);
                                }
                            }
                            if matches!(self.peek(), Some(Token::Comma)) {
                                self.pos += 1;
                            } else {
                                break;
                            }
                        }
                    }
                    self.exit_depth();
                    if !matches!(self.peek(), Some(Token::RParen)) {
                        return Err(ParamError::Syntax {
                            expr: self.expr.to_string(),
                            msg: format!("Schließende Klammer ')' nach Funktion '{name}' fehlt"),
                        });
                    }
                    self.pos += 1;
                    eval_builtin(&name, &args, self.expr)
                } else if name.eq_ignore_ascii_case("pi") {
                    Ok(std::f64::consts::PI)
                } else if let Some(&v) = self.env.get(&name) {
                    Ok(v)
                } else {
                    Err(ParamError::UnknownIdentifier(name))
                }
            }
            _ => Err(ParamError::Syntax {
                expr: self.expr.to_string(),
                msg: "Unerwartetes Ausdrucksende".to_string(),
            }),
        }
    }
}

fn eval_builtin(name: &str, args: &[f64], expr: &str) -> Result<f64, ParamError> {
    if args.iter().any(|a| !a.is_finite()) {
        return Err(ParamError::NonFinite(expr.to_string()));
    }
    let require = |n: usize| -> Result<(), ParamError> {
        if args.len() != n {
            Err(ParamError::Syntax {
                expr: expr.to_string(),
                msg: format!(
                    "Funktion '{name}' erwartet {n} Argument(e), erhalten: {}",
                    args.len()
                ),
            })
        } else {
            Ok(())
        }
    };
    let val = match name.to_ascii_lowercase().as_str() {
        "sin" => {
            require(1)?;
            args[0].to_radians().sin()
        }
        "cos" => {
            require(1)?;
            args[0].to_radians().cos()
        }
        "tan" => {
            require(1)?;
            args[0].to_radians().tan()
        }
        "asin" => {
            require(1)?;
            args[0].asin().to_degrees()
        }
        "acos" => {
            require(1)?;
            args[0].acos().to_degrees()
        }
        "atan" => {
            require(1)?;
            args[0].atan().to_degrees()
        }
        "sqrt" => {
            require(1)?;
            args[0].sqrt()
        }
        "abs" => {
            require(1)?;
            args[0].abs()
        }
        "floor" => {
            require(1)?;
            args[0].floor()
        }
        "ceil" => {
            require(1)?;
            args[0].ceil()
        }
        "round" => {
            require(1)?;
            args[0].round()
        }
        "min" => {
            require(2)?;
            args[0].min(args[1])
        }
        "max" => {
            require(2)?;
            args[0].max(args[1])
        }
        _ => {
            return Err(ParamError::Syntax {
                expr: expr.to_string(),
                msg: format!("Unbekannte Funktion '{name}'"),
            });
        }
    };
    if !val.is_finite() {
        return Err(ParamError::NonFinite(expr.to_string()));
    }
    Ok(val)
}

/// Evaluate a single expression against an already-resolved parameter map.
pub fn eval_expression(expr: &str, env: &HashMap<String, f64>) -> Result<f64, ParamError> {
    let trimmed = expr.trim();
    if trimmed.is_empty() {
        return Err(ParamError::EmptyExpression(String::new()));
    }
    let tokens = tokenize(trimmed)?;
    let mut parser = Parser {
        expr: trimmed,
        tokens,
        pos: 0,
        depth: 0,
        env,
    };
    let val = parser.parse_add_sub()?;
    if parser.pos != parser.tokens.len() {
        return Err(ParamError::Syntax {
            expr: trimmed.to_string(),
            msg: "Unerwartete Zeichen am Ausdrucksende".to_string(),
        });
    }
    if !val.is_finite() {
        return Err(ParamError::NonFinite(trimmed.to_string()));
    }
    Ok(val)
}

/// Resolve all global parameters in topological dependency order with cycle detection.
pub fn resolve_parameters(
    params: &[GlobalParameter],
) -> (HashMap<String, f64>, Vec<(String, ParamError)>) {
    let mut map: HashMap<&str, &GlobalParameter> = HashMap::with_capacity(params.len());
    let mut errors = Vec::new();
    let mut duplicates = HashSet::new();
    for p in params {
        if map.insert(p.name.as_str(), p).is_some() {
            duplicates.insert(p.name.as_str());
            errors.push((
                p.name.clone(),
                ParamError::Syntax {
                    expr: p.expr.clone(),
                    msg: format!("Doppelter Parametername '{}'", p.name),
                },
            ));
        }
    }

    struct ResolveState<'a> {
        map: HashMap<&'a str, &'a GlobalParameter>,
        duplicates: HashSet<&'a str>,
        resolved: HashMap<String, f64>,
        errors: Vec<(String, ParamError)>,
        visiting: HashSet<&'a str>,
        visited: HashSet<&'a str>,
        stack: Vec<&'a str>,
    }

    impl<'a> ResolveState<'a> {
        fn visit(&mut self, name: &'a str) {
            if self.visited.contains(name) || self.duplicates.contains(name) {
                return;
            }
            if self.visiting.contains(name) {
                let start_idx = self.stack.iter().position(|&s| s == name).unwrap_or(0);
                let mut cycle: Vec<&str> = self.stack[start_idx..].to_vec();
                cycle.push(name);
                let cycle_desc = cycle.join(" -> ");
                // Record the cycle error for EVERY participant so unwinding nodes do not emit
                // spurious UnknownIdentifier errors.
                for &member in &self.stack[start_idx..] {
                    if !self.errors.iter().any(|(n, _)| n == member) {
                        self.errors
                            .push((member.to_string(), ParamError::Cycle(cycle_desc.clone())));
                    }
                }
                return;
            }
            let Some(&param) = self.map.get(name) else {
                return;
            };
            self.visiting.insert(name);
            self.stack.push(name);

            match extract_identifiers(&param.expr) {
                Ok(deps) => {
                    for dep in &deps {
                        if let Some((&dep_key, _)) = self.map.get_key_value(dep.as_str()) {
                            self.visit(dep_key);
                        }
                    }
                    if !self.errors.iter().any(|(n, _)| n == name) {
                        match eval_expression(&param.expr, &self.resolved) {
                            Ok(v) => {
                                self.resolved.insert(name.to_string(), v);
                            }
                            Err(e) => {
                                self.errors.push((name.to_string(), e));
                            }
                        }
                    }
                }
                Err(e) => self.errors.push((name.to_string(), e)),
            }

            self.stack.pop();
            self.visiting.remove(name);
            self.visited.insert(name);
        }
    }

    let mut state = ResolveState {
        map,
        duplicates,
        resolved: HashMap::new(),
        errors,
        visiting: HashSet::new(),
        visited: HashSet::new(),
        stack: Vec::new(),
    };

    for p in params {
        state.visit(p.name.as_str());
    }

    (state.resolved, state.errors)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn resolves_chained_equations_and_builtins() {
        let params = vec![
            GlobalParameter::new("Flansch_D", "110"),
            GlobalParameter::new("Teilkreis", "Flansch_D * 0.8"),
            GlobalParameter::new("Wand", "max(4, (Flansch_D - Teilkreis) / 4)"),
            GlobalParameter::new("Diag", "sqrt(3^2 + 4^2)"),
            GlobalParameter::new("Trig", "sin(30) + cos(60)"),
        ];
        let (vals, errs) = resolve_parameters(&params);
        assert!(errs.is_empty(), "unexpected errors: {errs:?}");
        assert!((vals["Flansch_D"] - 110.0).abs() < 1e-9);
        assert!((vals["Teilkreis"] - 88.0).abs() < 1e-9);
        assert!((vals["Wand"] - 5.5).abs() < 1e-9);
        assert!((vals["Diag"] - 5.0).abs() < 1e-9);
        assert!((vals["Trig"] - 1.0).abs() < 1e-9);
    }

    #[test]
    fn detects_cyclic_parameter_equations() {
        let params = vec![
            GlobalParameter::new("A", "B + 10"),
            GlobalParameter::new("B", "A * 2"),
        ];
        let (_vals, errs) = resolve_parameters(&params);
        assert!(
            errs.iter().any(|(_, e)| matches!(e, ParamError::Cycle(_))),
            "expected cycle error, got: {errs:?}"
        );
    }

    #[test]
    fn rejects_division_by_zero_and_unknown_identifier() {
        let env = HashMap::new();
        assert!(matches!(
            eval_expression("10 / (5 - 5)", &env),
            Err(ParamError::DivisionByZero(_))
        ));
        assert!(matches!(
            eval_expression("MissingVar + 1", &env),
            Err(ParamError::UnknownIdentifier(_))
        ));
    }

    #[test]
    fn rejects_nan_in_min_max_duplicate_names_and_propagates_cycles() {
        let env = HashMap::new();
        assert!(matches!(
            eval_expression("max(0, sqrt(-1))", &env),
            Err(ParamError::NonFinite(_))
        ));
        assert!(matches!(
            eval_expression("min(1, (-1)^0.5)", &env),
            Err(ParamError::NonFinite(_))
        ));
        // Standard unary vs exponentiation precedence: -2^2 = -4, (-2)^2 = 4, 2^-3 = 0.125
        assert!((eval_expression("-2^2", &env).unwrap() + 4.0).abs() < 1e-12);
        assert!((eval_expression("(-2)^2", &env).unwrap() - 4.0).abs() < 1e-12);
        assert!((eval_expression("2^-3", &env).unwrap() - 0.125).abs() < 1e-12);
        assert!(matches!(
            eval_expression("1e2e3", &env),
            Err(ParamError::Syntax { .. })
        ));

        // Cycle A -> B -> A must report Cycle on BOTH A and B (never spurious UnknownIdentifier)
        let cyc = vec![
            GlobalParameter::new("A", "B + 1"),
            GlobalParameter::new("B", "A * 2"),
        ];
        let (_vals, errs) = resolve_parameters(&cyc);
        assert_eq!(
            errs.len(),
            2,
            "expected cycle errors for both A and B: {errs:?}"
        );
        assert!(
            errs.iter().all(|(_, e)| matches!(e, ParamError::Cycle(_))),
            "all cycle participants must get ParamError::Cycle, got: {errs:?}"
        );

        // Duplicate parameter names must produce an explicit error
        let dups = vec![
            GlobalParameter::new("D", "10"),
            GlobalParameter::new("D", "20"),
        ];
        let (_vals, dup_errs) = resolve_parameters(&dups);
        assert!(
            dup_errs
                .iter()
                .any(|(n, e)| n == "D" && matches!(e, ParamError::Syntax { .. })),
            "expected duplicate parameter error, got: {dup_errs:?}"
        );
    }

    #[test]
    fn rejects_expressions_exceeding_max_nesting_depth() {
        let env = HashMap::new();

        // Depth within MAX_EXPR_DEPTH (64) must succeed
        let ok_expr = format!(
            "{}42{}",
            "(".repeat(MAX_EXPR_DEPTH),
            ")".repeat(MAX_EXPR_DEPTH)
        );
        assert!((eval_expression(&ok_expr, &env).unwrap() - 42.0).abs() < 1e-12);

        // Parentheses nesting > 64 must return a clean Syntax error instead of overflowing stack
        let deep_parens = format!(
            "{}1{}",
            "(".repeat(MAX_EXPR_DEPTH + 1),
            ")".repeat(MAX_EXPR_DEPTH + 1)
        );
        assert!(matches!(
            eval_expression(&deep_parens, &env),
            Err(ParamError::Syntax { .. })
        ));

        // Deeply nested unary signs > 64 must also be rejected cleanly
        let deep_unary = format!("{}1", "-".repeat(MAX_EXPR_DEPTH + 1));
        assert!(matches!(
            eval_expression(&deep_unary, &env),
            Err(ParamError::Syntax { .. })
        ));

        // Deeply nested function calls > 64 must also be rejected cleanly
        let deep_fn = format!(
            "{}5{}",
            "abs(".repeat(MAX_EXPR_DEPTH + 1),
            ")".repeat(MAX_EXPR_DEPTH + 1)
        );
        assert!(matches!(
            eval_expression(&deep_fn, &env),
            Err(ParamError::Syntax { .. })
        ));
    }
}
