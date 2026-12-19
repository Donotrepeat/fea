//! Structural supports → DOF map — task M1-13 (contracts §10).
//!
//! [`build_supports`] turns the case's structural BCs (`Fixed`, `Pinned`) into
//! prescribed DOFs on a [`DofMapBuilder`] and records, for every physical
//! structural DOF, which BC constrained it ([`SupportMap`]). DOF numbering is
//! the structural convention `dof = 3·node + comp` (contracts §9.3, comp
//! 0 = x, 1 = y, 2 = z); supports always prescribe the value `0.0` (rigid
//! ground). Non-structural BCs (thermal, CFD) are ignored — case validation
//! has already rejected those that do not fit the analysis.
//!
//! Overlapping supports are allowed as long as they agree on the value
//! (always true here): the DOF is prescribed twice to `0.0` and
//! [`SupportMap::owner`] keeps the *first* BC index.

use fema_core::case::{BcSpec, Dof};
use fema_core::fem_input::FemInput;
use fema_fem::dofmap::DofMapBuilder;
use tracing::info;

use crate::error::StructuralError;

/// Which BC prescribed each physical structural DOF (contracts §10).
///
/// `owner[dof]` is the zero-based index into `Case::bcs` of the **first** BC
/// that constrained the DOF, or `None` when the DOF is free. The vector is
/// indexed with the structural convention `dof = 3·node + comp` and has
/// length `3 · n_nodes`.
#[derive(Debug, Clone, PartialEq, Eq, Default)]
pub struct SupportMap {
    /// BC index (`Case::bcs`) of the first BC that prescribed the DOF.
    pub owner: Vec<Option<u16>>,
}

/// Translates the case's structural BCs into prescribed DOFs (contracts §10).
///
/// `Fixed { group }` prescribes all 3 translation components of every node of
/// the group (faces, edges, vertices or volumes) to `0.0`; `Pinned { group,
/// dofs }` prescribes only the listed components (`x` = 0, `y` = 1, `z` = 2).
/// Every constraint is written into `b` — a builder whose physical DOF count
/// is not `3 · mesh.n_nodes()` fails with a range error on first use. Non-
/// structural BCs are skipped. For each structural BC an `info!` log line
/// reports the number of DOFs it constrains.
///
/// # Errors
/// [`StructuralError::Group`] when a BC references an unknown group;
/// [`StructuralError::Invalid`] when a BC's group resolves to no nodes, the
/// case has more than `u16::MAX` BCs (the [`SupportMap::owner`] index limit),
/// or the DOF map builder rejects a prescription.
pub fn build_supports(
    input: &FemInput,
    b: &mut DofMapBuilder,
) -> Result<SupportMap, StructuralError> {
    let bcs = &input.case.bcs;
    if bcs.len() > u16::MAX as usize {
        return Err(StructuralError::Invalid(format!(
            "case has {} boundary conditions, but support ownership can name \
             at most {} (u16::MAX) of them; split the case",
            bcs.len(),
            u16::MAX
        )));
    }

    let mut owner = vec![None; 3 * input.mesh.n_nodes()];
    for (index, bc) in bcs.iter().enumerate() {
        // Non-structural BCs are handled by the thermal / CFD solvers.
        let (group, components): (&str, &[Dof]) = match bc {
            BcSpec::Fixed { group } => (group, &[Dof::X, Dof::Y, Dof::Z]),
            BcSpec::Pinned { group, dofs } => (group, dofs),
            _ => continue,
        };

        let resolved = input.groups.get(group)?;
        if resolved.nodes.is_empty() {
            return Err(StructuralError::Invalid(format!(
                "bc[{index}] ({}): group '{group}' resolves to no nodes; add \
                 faces, edges, vertices or volumes to the group definition",
                bc.type_name()
            )));
        }

        let mut count = 0_usize;
        for &node in &resolved.nodes {
            for &component in components {
                // Structural DOF numbering: dof = 3·node + comp (§9.3).
                let dof = 3 * node as usize + component_index(component);
                b.prescribe(dof, 0.0)?;
                // First BC wins the ownership; later BCs re-prescribe 0.0,
                // which the builder accepts as consistent.
                if owner[dof].is_none() {
                    owner[dof] = Some(index as u16);
                }
                count += 1;
            }
        }
        info!(
            bc = index,
            group = %group,
            constrained = count,
            "{} support",
            bc.type_name()
        );
    }

    Ok(SupportMap { owner })
}

/// Maps a case-file DOF selector to its component index (§9.3).
fn component_index(component: Dof) -> usize {
    match component {
        Dof::X => 0,
        Dof::Y => 1,
        Dof::Z => 2,
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeMap;

    use fema_core::assign::ElementMaterials;
    use fema_core::case::BcSpec;
    use fema_core::fem_input::FemInput;
    use fema_core::groups::{GroupDef, ResolvedGroup, ResolvedGroups, resolve_groups};
    use fema_core::mesh::Mesh;
    use fema_fem::dofmap::{DofKind, DofMapBuilder};
    use fema_testkit::box_mesh::{BoxMeshSpec, box_mesh, face};
    use fema_testkit::cases::{face_group, steel, structural_case};

    use super::*;

    /// Unit box [0,1]³ with 2×2×2 cells: 125 nodes on the double grid,
    /// 375 structural DOFs, one CAD volume, faces 1–6 as in the testkit
    /// box mesher.
    fn unit_box_mesh() -> Mesh {
        box_mesh(&BoxMeshSpec {
            min: [0.0, 0.0, 0.0],
            max: [1.0, 1.0, 1.0],
            divisions: [2, 2, 2],
        })
    }

    /// Bundles a box mesh with a case carrying `bcs` and `group_defs` into a
    /// [`FemInput`]. Materials are empty: `build_supports` never reads them.
    fn box_input(bcs: Vec<BcSpec>, group_defs: &[(&str, GroupDef)]) -> FemInput<'static> {
        let mesh = Box::leak(Box::new(unit_box_mesh()));
        let defs: BTreeMap<String, GroupDef> = group_defs
            .iter()
            .map(|(name, def)| ((*name).to_owned(), def.clone()))
            .collect();
        let groups = Box::leak(Box::new(
            resolve_groups(mesh, &defs).expect("box mesh resolves all group tags"),
        ));
        let case = Box::leak(Box::new(structural_case(
            "supports",
            defs,
            vec![steel(vec![])],
            bcs,
            vec![],
        )));
        let materials = Box::leak(Box::new(ElementMaterials::default()));
        FemInput::new(case, mesh, groups, materials)
    }

    /// Runs [`build_supports`] on a fresh builder of box-mesh size.
    fn run(input: &FemInput) -> Result<(SupportMap, DofMapBuilder), crate::StructuralError> {
        let mut b = DofMapBuilder::new(3 * input.mesh.n_nodes());
        let map = build_supports(input, &mut b)?;
        Ok((map, b))
    }

    /// Nodes of `mesh` on the plane `axis == value` (grid nodes only; every
    /// node of the structured box mesh lies on grid positions).
    fn nodes_on_plane(mesh: &Mesh, axis: usize, value: f64) -> Vec<usize> {
        (0..mesh.n_nodes())
            .filter(|&n| mesh.nodes[n][axis] == value)
            .collect()
    }

    #[test]
    fn fixed_on_xmin_constrains_three_dofs_per_face_node() {
        let input = box_input(
            vec![BcSpec::Fixed {
                group: "xmin".to_owned(),
            }],
            &[("xmin", face_group(&[face::XMIN]))],
        );
        let (map, b) = run(&input).expect("fixed support on xmin");

        let mesh = input.mesh;
        let face_nodes = nodes_on_plane(mesh, 0, mesh.bbox().min[0]);
        assert_eq!(face_nodes.len(), 25, "xmin face of a 2×2×2 box");

        // Every DOF of every face node is prescribed by bc[0].
        for &node in &face_nodes {
            for dof in 3 * node..3 * node + 3 {
                assert_eq!(map.owner[dof], Some(0), "dof {dof} owner");
            }
        }
        // 25 nodes × 3 components.
        let n_prescribed = map.owner.iter().filter(|o| o.is_some()).count();
        assert_eq!(n_prescribed, 75);
        assert_eq!(map.owner.len(), 3 * mesh.n_nodes());

        // The builder actually prescribed those DOFs to 0.0.
        let dofmap = b.build().expect("consistent prescriptions");
        assert_eq!(dofmap.n_eq(), 375 - 75);
        assert_eq!(dofmap.prescribed_dofs().count(), 75);
        for &node in &face_nodes {
            for dof in 3 * node..3 * node + 3 {
                assert_eq!(dofmap.prescribed_value(dof), Some(0.0));
            }
        }
    }

    #[test]
    fn pinned_z_on_zmin_constrains_one_dof_per_node() {
        let input = box_input(
            vec![BcSpec::Pinned {
                group: "zmin".to_owned(),
                dofs: vec![Dof::Z],
            }],
            &[("zmin", face_group(&[face::ZMIN]))],
        );
        let (map, b) = run(&input).expect("pinned support on zmin");

        let mesh = input.mesh;
        let face_nodes = nodes_on_plane(mesh, 2, mesh.bbox().min[2]);
        assert_eq!(face_nodes.len(), 25, "zmin face of a 2×2×2 box");

        for &node in &face_nodes {
            // Only the z component (comp 2) is prescribed.
            assert_eq!(map.owner[3 * node + 2], Some(0));
            assert_eq!(map.owner[3 * node], None, "x of node {node} stays free");
            assert_eq!(map.owner[3 * node + 1], None, "y of node {node} stays free");
        }
        assert_eq!(map.owner.iter().filter(|o| o.is_some()).count(), 25);

        let dofmap = b.build().expect("consistent prescriptions");
        assert_eq!(dofmap.n_eq(), 375 - 25);
        for &node in &face_nodes {
            assert_eq!(dofmap.prescribed_value(3 * node + 2), Some(0.0));
            assert!(matches!(dofmap.kind(3 * node), DofKind::Free(_)));
        }
    }

    #[test]
    fn overlapping_fixed_and_pinned_keep_first_owner_without_error() {
        // Fixed on xmin (bc[0]) and pinned z on zmin (bc[1]) share the 5
        // nodes of the edge x = xmin, z = zmin.
        let input = box_input(
            vec![
                BcSpec::Fixed {
                    group: "xmin".to_owned(),
                },
                BcSpec::Pinned {
                    group: "zmin".to_owned(),
                    dofs: vec![Dof::Z],
                },
            ],
            &[
                ("xmin", face_group(&[face::XMIN])),
                ("zmin", face_group(&[face::ZMIN])),
            ],
        );
        let (map, b) = run(&input).expect("overlapping supports agree on 0.0");

        let mesh = input.mesh;
        let min = mesh.bbox().min;
        let shared: Vec<usize> = (0..mesh.n_nodes())
            .filter(|&n| mesh.nodes[n][0] == min[0] && mesh.nodes[n][2] == min[2])
            .collect();
        assert_eq!(shared.len(), 5, "shared edge of the two faces");

        for &node in &shared {
            // The overlap keeps the owner of the first BC (fixed, bc[0]).
            assert_eq!(map.owner[3 * node + 2], Some(0), "shared z dof owner");
        }
        // The pinned-only dofs (zmin face, x ≠ xmin) belong to bc[1].
        let zmin_nodes = nodes_on_plane(mesh, 2, min[2]);
        let pinned_only: Vec<usize> = zmin_nodes
            .iter()
            .copied()
            .filter(|&n| mesh.nodes[n][0] != min[0])
            .collect();
        assert_eq!(pinned_only.len(), 20);
        for &node in &pinned_only {
            assert_eq!(map.owner[3 * node + 2], Some(1));
        }

        let dofmap = b
            .build()
            .expect("overlapping 0.0 prescriptions are accepted");
        // Fixed face (75) + pinned-only dofs (20) = 95 prescribed.
        assert_eq!(dofmap.prescribed_dofs().count(), 75 + 20);
    }

    #[test]
    fn non_structural_bcs_are_ignored_but_shift_bc_indices() {
        // bc[0] is thermal and skipped; bc[1] is the first structural one,
        // so its owner index is 1.
        let input = box_input(
            vec![
                BcSpec::Temperature {
                    group: "xmin".to_owned(),
                    value: 300.0,
                },
                BcSpec::Fixed {
                    group: "xmin".to_owned(),
                },
            ],
            &[("xmin", face_group(&[face::XMIN]))],
        );
        let (map, _) = run(&input).expect("thermal bc ignored");

        for owner in &map.owner {
            assert!(owner.is_none() || *owner == Some(1));
        }
        assert_eq!(map.owner.iter().filter(|o| o.is_some()).count(), 75);
    }

    #[test]
    fn empty_group_errors_naming_the_bc() {
        // Built by hand: resolve_groups would already reject an empty group,
        // so this exercises the defensive path with a caller-supplied map.
        let mesh = unit_box_mesh();
        let groups = ResolvedGroups {
            groups: BTreeMap::from([("nothing".to_owned(), ResolvedGroup::default())]),
        };
        let case = structural_case(
            "supports",
            BTreeMap::from([("nothing".to_owned(), GroupDef::default())]),
            vec![steel(vec![])],
            vec![BcSpec::Fixed {
                group: "nothing".to_owned(),
            }],
            vec![],
        );
        let materials = ElementMaterials::default();
        let input = FemInput::new(&case, &mesh, &groups, &materials);

        let error = run(&input).expect_err("empty group must error");
        let message = error.to_string();
        assert!(
            message.contains("bc[0]") && message.contains("nothing"),
            "error must name the bc path and group: {message}"
        );
    }

    #[test]
    fn unknown_group_propagates_group_error_with_suggestion() {
        let input = box_input(
            vec![BcSpec::Fixed {
                group: "xmi".to_owned(),
            }],
            &[("xmin", face_group(&[face::XMIN]))],
        );
        let error = run(&input).expect_err("unknown group");
        let message = error.to_string();
        assert!(
            message.contains("unknown group 'xmi'") && message.contains("did you mean 'xmin'"),
            "unexpected message: {message}"
        );
    }

    #[test]
    fn more_bcs_than_u16_max_are_rejected() {
        // One valid BC repeated beyond the u16 ownership limit; the length
        // check fires before any DOF is touched, so this stays fast.
        let bc = BcSpec::Fixed {
            group: "xmin".to_owned(),
        };
        let input = box_input(
            vec![bc; u16::MAX as usize + 1],
            &[("xmin", face_group(&[face::XMIN]))],
        );
        let error = run(&input).expect_err("bc list exceeds u16::MAX");
        let message = error.to_string();
        assert!(
            message.contains("boundary conditions"),
            "unexpected message: {message}"
        );
    }

    #[test]
    fn no_structural_bcs_leave_everything_free() {
        let input = box_input(
            vec![BcSpec::Temperature {
                group: "xmin".to_owned(),
                value: 300.0,
            }],
            &[("xmin", face_group(&[face::XMIN]))],
        );
        let (map, b) = run(&input).expect("no structural bc");
        assert_eq!(map.owner, vec![None; 3 * input.mesh.n_nodes()]);
        assert_eq!(b.build().expect("all free").n_eq(), 375);
    }
}
