use std::io::{BufWriter, Write};
use std::path::Path;

use tempfile::NamedTempFile;

use crate::Trace;

use super::destination::{ExportPaths, begin_pair, parent_directory};
use super::error::ExportError;
use super::paired_files::commit_pair;

impl Trace {
    /**
     * Export this trace to a CSV file and a companion `.meta.json` file.
     * Existing output files cause an error. Both files are staged beside their
     * destinations before either destination is changed.
     */
    pub fn export_csv(&self, path: impl AsRef<Path>) -> Result<ExportPaths, ExportError> {
        self.export_csv_with_overwrite(path, false)
    }

    /**
     * Export this trace to a CSV file and companion metadata file, optionally
     * replacing existing regular files. The pair cannot be committed atomically;
     * recoverable failures attempt to restore the prior files.
     */
    pub fn export_csv_with_overwrite(
        &self,
        path: impl AsRef<Path>,
        overwrite: bool,
    ) -> Result<ExportPaths, ExportError> {
        let paths = ExportPaths::from_csv_path(path.as_ref())?;
        let parent = parent_directory(&paths.csv);
        std::fs::create_dir_all(parent)?;

        let lock = begin_pair(&paths, overwrite)?;
        let mut csv_stage = NamedTempFile::new_in(parent)?;
        {
            let mut writer = BufWriter::new(csv_stage.as_file_mut());
            super::csv::write(self, &mut writer)?;
            writer.flush()?;
        }
        csv_stage.as_file().sync_all()?;
        let mut metadata_stage = NamedTempFile::new_in(parent)?;
        {
            let mut writer = BufWriter::new(metadata_stage.as_file_mut());
            super::metadata::write(self, &mut writer)?;
            writer.flush()?;
        }
        metadata_stage.as_file().sync_all()?;
        commit_pair(&paths, csv_stage, metadata_stage, overwrite, lock)?;
        Ok(paths)
    }
}
