
using System;
using System.IO;
using UnityEngine;

namespace NRPathfinding
{
    public static class NRNavigation2DJsonSerializer
    {
        public static void Save(
            string filePath,
            NRNavigation2DDocument document)
        {
            if (document == null)
                throw new ArgumentNullException(
                    nameof(document));

            if (string.IsNullOrWhiteSpace(filePath))
                throw new ArgumentException(
                    "文件路径不能为空。",
                    nameof(filePath));

            string directory =
                Path.GetDirectoryName(
                    Path.GetFullPath(filePath));

            Directory.CreateDirectory(directory);

            string json =
                JsonUtility.ToJson(document, true);

            File.WriteAllText(filePath, json);
        }

        public static NRNavigation2DDocument Load(
            string filePath)
        {
            if (string.IsNullOrWhiteSpace(filePath))
                throw new ArgumentException(
                    "文件路径不能为空。",
                    nameof(filePath));

            string json = File.ReadAllText(filePath);

            NRNavigation2DDocument document =
                JsonUtility.FromJson<
                    NRNavigation2DDocument>(json);

            if (document == null)
                throw new InvalidDataException(
                    "导航编辑文档读取失败。");

            if (document.Version != 1)
                throw new NotSupportedException(
                    "不支持的导航文档版本：" +
                    document.Version);

            return document;
        }
    }
}
