use std::collections::BTreeSet;

use crate::blb::{BlbCheckpoint, BlbDefinition, HEAD_CHECKPOINT};
use crate::git::GitRepository;

use super::{BlbSelection, ResolvedTarget, RunnerError};

pub(super) fn resolve_targets(
    repository: &GitRepository,
    head: &str,
    current_source_fingerprint: &str,
    definition: &BlbDefinition,
    selection: &BlbSelection,
) -> Result<Vec<ResolvedTarget>, RunnerError> {
    let mut targets = Vec::new();
    match selection {
        BlbSelection::Worktree => targets.push(worktree_target(head, current_source_fingerprint)),
        BlbSelection::HeadOnly => targets.push(ResolvedTarget {
            name: HEAD_CHECKPOINT.to_owned(),
            git_reference: HEAD_CHECKPOINT.to_owned(),
            commit: Some(head.to_owned()),
            description: Some("current committed revision".to_owned()),
            use_worktree: false,
            resolution_error: None,
        }),
        BlbSelection::Declared => {
            for checkpoint in definition.checkpoints_with_head() {
                targets.push(resolve_checkpoint(repository, &checkpoint));
            }
        }
        BlbSelection::Names(names) => {
            let available = definition.checkpoints_with_head();
            for name in names {
                if name == "WORKTREE" {
                    targets.push(worktree_target(head, current_source_fingerprint));
                    continue;
                }
                let checkpoint = available
                    .iter()
                    .find(|checkpoint| &checkpoint.name == name)
                    .ok_or_else(|| {
                        RunnerError::Selection(format!("unknown checkpoint {name:?}"))
                    })?;
                targets.push(resolve_checkpoint(repository, checkpoint));
            }
        }
        BlbSelection::References(references) => {
            for reference in references {
                targets.push(resolve_reference(
                    repository,
                    reference,
                    sanitize_reference(reference),
                    None,
                ));
            }
        }
        BlbSelection::NamedReferences(references) => {
            for (name, reference) in references {
                targets.push(resolve_reference(repository, reference, name.clone(), None));
            }
        }
        BlbSelection::Revisions {
            baseline,
            candidate,
        } => {
            let base = resolve_selector(
                repository,
                head,
                current_source_fingerprint,
                definition,
                baseline,
            )?;
            let mut head_target = resolve_selector(
                repository,
                head,
                current_source_fingerprint,
                definition,
                candidate,
            )?;
            if base.name == head_target.name {
                head_target.name = format!("{}-candidate", head_target.name);
            }
            targets.push(base);
            targets.push(head_target);
        }
    }
    let mut names = BTreeSet::new();
    for target in &mut targets {
        let original = target.name.clone();
        let mut suffix = 1_u32;
        while !names.insert(target.name.clone()) {
            target.name = format!("{original}-{suffix}");
            suffix += 1;
        }
    }
    Ok(targets)
}

fn resolve_selector(
    repository: &GitRepository,
    head: &str,
    current_source_fingerprint: &str,
    definition: &BlbDefinition,
    selector: &str,
) -> Result<ResolvedTarget, RunnerError> {
    match selector {
        "first" => definition
            .checkpoints
            .first()
            .map(|checkpoint| resolve_checkpoint(repository, checkpoint))
            .ok_or_else(|| {
                RunnerError::Selection("benchmark has no declared first checkpoint".to_owned())
            }),
        "last" => definition
            .checkpoints
            .last()
            .map(|checkpoint| resolve_checkpoint(repository, checkpoint))
            .ok_or_else(|| {
                RunnerError::Selection("benchmark has no declared last checkpoint".to_owned())
            }),
        HEAD_CHECKPOINT => Ok(ResolvedTarget {
            name: HEAD_CHECKPOINT.to_owned(),
            git_reference: HEAD_CHECKPOINT.to_owned(),
            commit: Some(head.to_owned()),
            description: Some("current committed revision".to_owned()),
            use_worktree: false,
            resolution_error: None,
        }),
        "WORKTREE" => Ok(worktree_target(head, current_source_fingerprint)),
        value => {
            if let Some(checkpoint) = definition
                .checkpoints
                .iter()
                .find(|checkpoint| checkpoint.name == value || checkpoint.git == value)
            {
                return Ok(resolve_checkpoint(repository, checkpoint));
            }
            Ok(resolve_reference(
                repository,
                value,
                sanitize_reference(value),
                None,
            ))
        }
    }
}

fn resolve_checkpoint(repository: &GitRepository, checkpoint: &BlbCheckpoint) -> ResolvedTarget {
    if checkpoint.name == HEAD_CHECKPOINT {
        return resolve_reference(
            repository,
            &checkpoint.git,
            checkpoint.name.clone(),
            checkpoint.description.clone(),
        );
    }
    resolve_reference(
        repository,
        &checkpoint.git,
        checkpoint.name.clone(),
        checkpoint.description.clone(),
    )
}

fn resolve_reference(
    repository: &GitRepository,
    reference: &str,
    name: String,
    description: Option<String>,
) -> ResolvedTarget {
    match repository.resolve_commit(reference) {
        Ok(commit) => ResolvedTarget {
            name,
            git_reference: reference.to_owned(),
            commit: Some(commit),
            description,
            use_worktree: false,
            resolution_error: None,
        },
        Err(error) => ResolvedTarget {
            name,
            git_reference: reference.to_owned(),
            commit: None,
            description,
            use_worktree: false,
            resolution_error: Some(error.to_string()),
        },
    }
}

fn worktree_target(head: &str, source_fingerprint: &str) -> ResolvedTarget {
    ResolvedTarget {
        name: "WORKTREE".to_owned(),
        git_reference: "WORKTREE".to_owned(),
        commit: Some(head.to_owned()),
        description: Some(format!(
            "current working tree (source fingerprint {source_fingerprint})"
        )),
        use_worktree: true,
        resolution_error: None,
    }
}

fn sanitize_reference(reference: &str) -> String {
    let sanitized: String = reference
        .chars()
        .map(|character| {
            if character.is_ascii_alphanumeric() || "._-".contains(character) {
                character
            } else {
                '-'
            }
        })
        .collect();
    sanitized.chars().take(48).collect()
}
