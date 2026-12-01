#ifndef VCF_LGD_CSV_WRITER_H_
#define VCF_LGD_CSV_WRITER_H_

#include <fstream>
#include <string>
#include <vector>

namespace vcf_lgd
{

bool ensureParentDirectory(const std::string & filePath);
std::string csvFloat(float v);

class CsvWriter
{
public:
  CsvWriter();
  ~CsvWriter();

  bool open(const std::string & path, const std::string & header, bool overwrite);
  bool good() const;
  void writeRawLine(const std::string & line);
  void flush();

private:
  std::ofstream stream_;
};

} // namespace vcf_lgd

#endif
