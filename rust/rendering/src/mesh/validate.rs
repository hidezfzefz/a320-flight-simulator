//! Geometry sanity checks used by the mesh and scene tests (and available to
//! the backend as a cheap upload-time guard).

use super::Mesh;

/// A single geometry defect.
#[derive(Clone, Debug, PartialEq)]
pub enum MeshIssue {
    NonFinitePosition { vertex: usize },
    NonFiniteNormal { vertex: usize },
    NormalNotUnit { vertex: usize, length: f32 },
    NonFiniteColor { vertex: usize },
    NonFiniteUv { vertex: usize },
    IndexOutOfRange { index: usize },
    IndexCountNotMultipleOfThree,
    DegenerateTriangle { triangle: usize, area: f32 },
}

/// Summary of a validated mesh.
#[derive(Clone, Debug, PartialEq)]
pub struct GeometryReport {
    pub name: String,
    pub vertices: usize,
    pub triangles: usize,
    pub issues: Vec<MeshIssue>,
}

impl GeometryReport {
    pub fn is_valid(&self) -> bool { self.issues.is_empty() }
}

/// Validate a triangle-list mesh.
///
/// `normal_tol` is the allowed deviation of a normal from unit length;
/// `min_area` is the smallest accepted triangle area in mesh units squared.
/// All inputs are checked for finiteness before any division, so a NaN
/// cannot silently pass.
pub fn validate_mesh(mesh: &Mesh, normal_tol: f32) -> GeometryReport {
    let mut issues = Vec::new();
    let n = mesh.vertices.len();
    for (i, v) in mesh.vertices.iter().enumerate() {
        if !v.position.iter().all(|x| x.is_finite()) {
            issues.push(MeshIssue::NonFinitePosition { vertex: i });
        }
        if !v.normal.iter().all(|x| x.is_finite()) {
            issues.push(MeshIssue::NonFiniteNormal { vertex: i });
            continue;
        }
        let len = (v.normal[0] * v.normal[0] + v.normal[1] * v.normal[1] + v.normal[2] * v.normal[2]).sqrt();
        if !len.is_finite() || (len - 1.0).abs() > normal_tol {
            issues.push(MeshIssue::NormalNotUnit { vertex: i, length: len });
        }
        if !v.uv.iter().all(|x| x.is_finite()) {
            issues.push(MeshIssue::NonFiniteUv { vertex: i });
        }
        if !v.color.iter().all(|x| x.is_finite()) {
            issues.push(MeshIssue::NonFiniteColor { vertex: i });
        }
    }
    if mesh.indices.len() % 3 != 0 {
        issues.push(MeshIssue::IndexCountNotMultipleOfThree);
    }
    let min_area = 1e-10_f32;
    for (t, tri) in mesh.indices.chunks_exact(3).enumerate() {
        if tri.iter().any(|&i| i as usize >= n) {
            issues.push(MeshIssue::IndexOutOfRange { index: t });
            continue;
        }
        let a = mesh.vertices[tri[0] as usize].position;
        let b = mesh.vertices[tri[1] as usize].position;
        let c = mesh.vertices[tri[2] as usize].position;
        let u = [b[0] - a[0], b[1] - a[1], b[2] - a[2]];
        let v = [c[0] - a[0], c[1] - a[1], c[2] - a[2]];
        let cross = [
            u[1] * v[2] - u[2] * v[1],
            u[2] * v[0] - u[0] * v[2],
            u[0] * v[1] - u[1] * v[0],
        ];
        let area2 = (cross[0] * cross[0] + cross[1] * cross[1] + cross[2] * cross[2]).sqrt();
        if !area2.is_finite() || area2 * 0.5 < min_area {
            issues.push(MeshIssue::DegenerateTriangle { triangle: t, area: area2 * 0.5 });
        }
    }
    GeometryReport {
        name: mesh.name.clone(),
        vertices: n,
        triangles: mesh.indices.len() / 3,
        issues,
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::Vertex;

    fn triangle_mesh() -> Mesh {
        let mut m = Mesh::new("tri");
        let a = m.vertex(Vertex::new([0.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0]));
        let b = m.vertex(Vertex::new([1.0, 0.0, 0.0], [0.0, 0.0, 1.0], [1.0, 0.0]));
        let c = m.vertex(Vertex::new([0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 1.0]));
        m.triangle(a, b, c);
        m
    }

    #[test]
    fn accepts_a_clean_triangle() {
        let report = validate_mesh(&triangle_mesh(), 1e-3);
        assert!(report.is_valid(), "{:?}", report.issues);
        assert_eq!(report.triangles, 1);
    }

    #[test]
    fn rejects_nan_zero_normals_and_degenerate_triangles() {
        let mut m = triangle_mesh();
        m.vertices[0].position[0] = f32::NAN;
        let report = validate_mesh(&m, 1e-3);
        assert!(report.issues.contains(&MeshIssue::NonFinitePosition { vertex: 0 }));

        let mut m = triangle_mesh();
        m.vertices[1].normal = [0.0, 0.0, 0.0];
        let report = validate_mesh(&m, 1e-3);
        assert!(matches!(report.issues.first(), Some(MeshIssue::NormalNotUnit { .. })));

        let mut m = triangle_mesh();
        let d = m.vertex(Vertex::new([2.0, 0.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0]));
        m.triangle(0, 1, d);
        let report = validate_mesh(&m, 1e-3);
        assert!(report.issues.iter().any(|i| matches!(i, MeshIssue::DegenerateTriangle { .. })));
    }

    #[test]
    fn rejects_out_of_range_indices() {
        let mut m = triangle_mesh();
        m.indices[2] = 999;
        let report = validate_mesh(&m, 1e-3);
        assert!(report.issues.iter().any(|i| matches!(i, MeshIssue::IndexOutOfRange { .. })));
    }
}
